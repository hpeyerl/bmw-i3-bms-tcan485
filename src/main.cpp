// =============================================================================
// BMWI3BMS.ino  - BMW i3 CSC BMS on LilyGo T-CAN485
//
// Hardware:
//   MCU       : ESP32 (dual-core Xtensa LX6 @ 240 MHz), 4 MB flash
//   CAN       : TWAI peripheral + SN65HVD231 transceiver
//   RS-485    : MAX13487EESA on UART2 (not used for BMW i3 CAN-only mode)
//   USB serial: CH9102 USB-UART bridge
//   Status LED: WS2812B on GPIO4 (see pin_config.h TODO for conflict note)
//   Boost EN  : GPIO16 must be HIGH immediately at boot
//
// Credits:
//   Collin Kidder  (collin80/TeslaBMS)         - original BMS architecture, MIT
//   Tom-evnut      (Tom-evnut/BMWPhevBMS)       - BMW i3 CSC CAN protocol, MIT
//   ronaegis       (ronaegis/tesla-bms-esp32s3) - ESP32-S3 TWAI port pattern, MIT
//
// Removed vs M5Dial v6:
//   - M5Unified / M5GFX / LVGL (no display)
//   - Tesla UART CMU path (BMSUtil, BMSModule UART read, Serial1 at 612500)
//   - Rotary encoder / buzzer
//   - Power-hold pin (no M5Dial latch)
//   - PMC low-voltage ISR (no equivalent on ESP32)
//
// SOC persistence:
//   No low-voltage ISR exists on ESP32. SOC is written to NVS every
//   SOC_SAVE_INTERVAL_MS while running. Up to that window may be lost on
//   unexpected power loss.
// =============================================================================

#include <Arduino.h>
#include <EEPROM.h>
#include <FastLED.h>
#include <Preferences.h>
#include <esp_system.h>   // esp_reset_reason()
#include "pin_config.h"
#include "bms_config.h"
#include "board_config.h"
#include "BMSModuleManager.h"
#include "SerialConsole.h"
#include "Logger.h"
#include "CANManager.h"
#include "WiFiManager.h"

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
BMSModuleManager bms;
SerialConsole    console;
EEPROMSettings   settings;
CANManager       can;
WiFiManager      wifi;

CRGB leds[WS2812_COUNT];

// Status strings populated by BMSModuleManager, read by WiFiManager
extern String bms_status;
extern String bms_modules_text;

// ---------------------------------------------------------------------------
// Timing
// ---------------------------------------------------------------------------
#define BMS_READ_INTERVAL_MS    1000
#define CAN_SEND_INTERVAL_MS    1000
#define SOC_SAVE_INTERVAL_MS   30000   // NVS SOC write interval (replaces LVD ISR)
#define LED_UPDATE_MS            500
#define CAN_LIVENESS_TIMEOUT_MS 20000  // self-restart if CAN RX silent this long while running

static uint32_t lastBmsRead   = 0;
static uint32_t lastCANSend   = 0;
static uint32_t lastSOCSave   = 0;
static uint32_t lastLEDUpdate = 0;

// ---------------------------------------------------------------------------
// Forward declarations
// ---------------------------------------------------------------------------
void loadSettings();
void applySettings();
void updateLED();

// ---------------------------------------------------------------------------
// Helpers exposed to SerialConsole
// ---------------------------------------------------------------------------
void stopWifiAndCan()
{
    if (can.isRunning())  can.end();
    if (wifi.isRunning()) wifi.end();
}

void setCANEnabled(bool en)
{
    if (en  && !can.isRunning()) can.begin();
    if (!en &&  can.isRunning()) can.end();
}

// ---------------------------------------------------------------------------
// Fault log / boot diagnostics  (NVS breadcrumb + reset-reason reporting)
//
// The BMS has no watchdog that reboots a wedged firmware, so when it DOES
// self-restart (the CAN liveness watchdog in loop()) we leave a breadcrumb in
// NVS and print why we last reset at boot. esp_reset_reason() covers panic /
// brownout / hardware-WDT / power-on automatically; the NVS note additionally
// captures our own intentional restarts and survives the reboot AND a later
// power cycle, so it's readable whenever a console is finally attached.
// Namespace "faultlog" is separate from the EEPROM/settings NVS namespace.
// ---------------------------------------------------------------------------
static Preferences faultLog;

static const char *resetReasonStr(esp_reset_reason_t r)
{
    switch (r) {
        case ESP_RST_POWERON:   return "power-on / hard reset";
        case ESP_RST_EXT:       return "external pin reset";
        case ESP_RST_SW:        return "software restart";
        case ESP_RST_PANIC:     return "panic / exception";
        case ESP_RST_INT_WDT:   return "interrupt watchdog";
        case ESP_RST_TASK_WDT:  return "task watchdog";
        case ESP_RST_WDT:       return "other watchdog";
        case ESP_RST_BROWNOUT:  return "brownout";
        case ESP_RST_DEEPSLEEP: return "deep-sleep wake";
        case ESP_RST_SDIO:      return "SDIO reset";
        default:                return "unknown";
    }
}

// Report why we last reset, plus any breadcrumb from a prior self-restart.
static void logBootReason()
{
    Logger::console("Reset reason: %s", resetReasonStr(esp_reset_reason()));

    faultLog.begin("faultlog", true);           // read-only
    String   last = faultLog.getString("reason", "");
    uint32_t cnt  = faultLog.getUInt("count", 0);
    faultLog.end();

    if (last.length())
        Logger::console("Last self-restart: \"%s\"  (self-restart count = %u)",
                        last.c_str(), (unsigned)cnt);
}

// Record why we are self-restarting, then reboot. Called by the liveness
// watchdog; also available for any future auto-recovery path.
static void faultRestart(const char *reason)
{
    Logger::console("*** SELF-RESTART: %s ***", reason);
    faultLog.begin("faultlog", false);          // read-write
    faultLog.putString("reason", reason);
    faultLog.putUInt("count", faultLog.getUInt("count", 0) + 1);
    faultLog.end();
    delay(100);                                 // let the log line flush
    ESP.restart();
}

// =============================================================================
// setup()
// =============================================================================
void setup()
{
    // Give the RTOS scheduler and WDT time to initialise before we do anything.
    // Without this, early GPIO activity can starve the idle task and trip the
    // Task WDT before Serial is even open (seen as TG1WDT_SYS_RESET boot loop).
    //delay(200);

    // Board-specific peripheral bring-up. These pins/peripherals are T-CAN485-
    // specific (boost converter, RS-485, contactor outputs, WS2812 on the RMT).
    // Other boards (e.g. T-2CAN, an ESP32-S3 where GPIO22-25 do not even exist
    // and FastLED's RMT path can hang) skip this until their own pin map is added
    // to board_config/pin_config; CAN pins come from board_config kBuses[].
#if defined(BOARD_TCAN485)
    // 1. Boost converter enable MUST be first - powers the SN65HVD231.
    //    Without this, CAN transceiver has no 3.3V supply.
    pinMode(PIN_BOOST_EN, OUTPUT);
    digitalWrite(PIN_BOOST_EN, HIGH);

    // 1.5 Enable CAN_SE to pull CAN transceiver pin 8 low.
    pinMode(PIN_CAN_SE, OUTPUT);
    digitalWrite(PIN_CAN_SE, LOW);

    // 2. RS-485 chip enable (MAX13487 auto-direction, drive HIGH to enable)
    pinMode(PIN_RS485_EN, OUTPUT);
    digitalWrite(PIN_RS485_EN, HIGH);

    // 3. Output GPIOs for contactors (default LOW = contactors open)
    pinMode(PIN_OUT_MAIN_POS,  OUTPUT); digitalWrite(PIN_OUT_MAIN_POS,  LOW);
    pinMode(PIN_OUT_MAIN_NEG,  OUTPUT); digitalWrite(PIN_OUT_MAIN_NEG,  LOW);
    pinMode(PIN_OUT_PRECHARGE, OUTPUT); digitalWrite(PIN_OUT_PRECHARGE, LOW);
    pinMode(PIN_OUT_AUX,       OUTPUT); digitalWrite(PIN_OUT_AUX,       LOW);

    // 4. Input GPIOs
    pinMode(PIN_IN_INTERLOCK1, INPUT_PULLUP);
    pinMode(PIN_IN_INTERLOCK2, INPUT_PULLUP);
    pinMode(PIN_BOOT_BTN,      INPUT_PULLUP);

    // 5. ADC resolution
    analogReadResolution(12);   // 12-bit (0-4095, 0-3.3V)

    // 6. Status LED
    // WARNING: PIN_WS2812 is defined as GPIO4, which on some T-CAN485 board
    // revisions is also the CAN RX pin. FastLED uses the RMT peripheral which
    // will conflict with TWAI on the same GPIO and cause an immediate WDT crash.
    FastLED.addLeds<WS2812B, PIN_WS2812, GRB>(leds, WS2812_COUNT);
    FastLED.setBrightness(40);
    leds[0] = CRGB::Blue; FastLED.show();
#endif // BOARD_TCAN485

    // 7. USB serial console (CH9102 bridge - no native USB CDC, skip !Serial wait)
    Serial.begin(115200);
    delay(500);   // let the CH9102 enumerate on the host before printing
    Logger::console("BMW i3 BMS T-CAN485 booting...");
    logBootReason();   // why did we last reset + any self-restart breadcrumb
    Logger::console("CAN pins: TX=GPIO%d RX=GPIO%d  (verify vs schematic!)",
                    PIN_CAN_TX, PIN_CAN_RX);
    Logger::console("NOTE: WS2812 LED disabled until CAN GPIO conflict resolved.");

    // 8. NVS / EEPROM settings
    EEPROM.begin(sizeof(EEPROMSettings));
    loadSettings();
    applySettings();

    // 9. WiFi (if enabled at boot)
    if (settings.wifiEnabled) {
        Logger::console("Starting WiFi (%s)...", settings.wifiMode == 1 ? "STA" : "AP");
        wifi.begin();
        Logger::console("WiFi %s: SSID=%s  http://%s",
                        settings.wifiMode == 1 ? "STA" : "AP",
                        settings.wifiSSID, wifi.getIP().c_str());
    } else {
        Logger::console("WiFi disabled. Enable with WIFI=1 then reboot.");
    }

    // 10. CAN - starts TWAI driver + RX FreeRTOS task on Core 0
    if (can.begin()) {
        Logger::console("CAN ready");
    } else {
        Logger::console("CAN FAILED - check GPIO%d/GPIO%d and PIN_BOOST_EN",
                        PIN_CAN_TX, PIN_CAN_RX);
    }

    Logger::console("Boot complete. Press H for menu.");
}

// =============================================================================
// loop()  - runs on Core 1 (Arduino default)
// =============================================================================
void loop()
{
    uint32_t now = millis();

    // --- CAN liveness watchdog ---
    // Nothing else reboots a wedged firmware. If the CAN RX task had been
    // receiving and then goes silent while the driver still claims to be
    // running, the bus/driver has wedged (e.g. the bus-off recovery race in
    // CANManager) -- self-restart to recover. Disarmed until the first frame is
    // seen (lastRx==0), so an idle bus / disconnected pack never reboot-loops.
    if (can.isRunning()) {
        // Elapsed-since-last-RX is computed inside CANManager (can't underflow the
        // cross-core timestamp); 0 = never seen (disarmed) or a frame just arrived.
        uint32_t silentMs = can.getMsSinceLastRx();
        if (silentMs > CAN_LIVENESS_TIMEOUT_MS) {
            faultRestart("CAN RX silent > liveness timeout");
        }
    }

    // --- Balance inhibit: CAN charger heartbeat (if enabled) ---
    bool canInhibit = (settings.canInhibitEnabled &&
                       can.isRunning() &&
                       !can.getChargerActive());
    bms.setBalanceInhibit(canInhibit);

    // --- BMS data read from CAN staging buffers ---
    if (now - lastBmsRead >= BMS_READ_INTERVAL_MS) {
        lastBmsRead = now;
        bms.getAllVoltTempFromCAN();

        if (Logger::isDebug()) {
            Logger::debug("%s", bms_status.c_str());
        }
    }

    // --- SimpBMS CAN TX ---
    if (can.isRunning() && (now - lastCANSend >= CAN_SEND_INTERVAL_MS)) {
        lastCANSend = now;
        can.sendBatterySummary();
    }

    // --- SOC save to NVS (replaces Teensy PMC low-voltage ISR) ---
    if (now - lastSOCSave >= SOC_SAVE_INTERVAL_MS) {
        lastSOCSave = now;
        // Re-use the existing settings struct - no new fields needed,
        // SOC is calculated dynamically from pack voltage each time.
        // If you add a persistent SOC field to EEPROMSettings in future,
        // write it here: settings.lastSOC = bms.getSoCPercent();
        // EEPROM.put(EEPROM_PAGE, settings); EEPROM.commit();
    }

    if (can.isRunning()) {
        // --- Per-bus CSC command sequencer. Each CSC bus is polled according to
        //     its own variant and cadence (Mini-E ~2ms, BMWI3 ~24ms). ---
        static uint32_t lastMiniECmd[MAX_CAN_BUSES] = {0};
        static bool     bmwReadyToTx[MAX_CAN_BUSES] = {false};
        static uint32_t lastBMWCmd[MAX_CAN_BUSES]   = {0};
        static uint32_t lastWake[MAX_CAN_BUSES]     = {0};
        for (int b = 0; b < kNumBuses; b++) {
            uint8_t v = settings.busVariant[b];
            if (v == CSC_VARIANT_MINIE) {
                // Mini-E: one frame per call cycling through 12 messages, ~2ms cadence
                if (now - lastMiniECmd[b] >= 2) {
                    lastMiniECmd[b] = now;
                    can.sendMiniECommand(b);
                }
            } else if (v == CSC_VARIANT_BMWI3) {
                // Rouse sleeping CSCs on THIS bus every 1s. The 0x130 wake frame
                // reaches the CSCs even un-ACKed, so it revives a bus whose CSCs
                // have slept - which the old "wait to hear a CSC first" gate could
                // never do (deadlock). Runs on EVERY CSC bus, not just bus 0 like
                // the console/web wake paths.
                if (now - lastWake[b] >= 1000) {
                    lastWake[b] = now;
                    can.sendI3WakeFrame(b);
                }
                // Poll at 24ms only while CSCs are actually being heard (<3s). When
                // the bus goes quiet, fall back to wake-only so the 24ms poll burst
                // doesn't hammer a sleeping/empty bus into bus-off.
                uint32_t newest = 0;
                for (int m = 1; m < I3_MAX_MODS; m++) {
                    uint32_t ls = can.getI3LastSeen(b, m);
                    if (ls > newest) newest = ls;
                }
                bool heard = (newest != 0) && (now - newest < 3000);
                if (heard && !bmwReadyToTx[b]) lastBMWCmd[b] = now; // (re)start cadence
                bmwReadyToTx[b] = heard;
                if (bmwReadyToTx[b] && now - lastBMWCmd[b] >= 24) {
                    lastBMWCmd[b] = now;
                    can.sendBMWI3Command(b);
                }
            }
        }
    }

    // --- Status LED (disabled until CAN/LED GPIO conflict resolved) ---
    if (now - lastLEDUpdate >= LED_UPDATE_MS) { lastLEDUpdate=now; updateLED(); }

    // --- Serial console ---
    console.loop();

    // --- WiFi housekeeping (AsyncWebServer is event-driven, loop is a no-op) ---
    if (wifi.isRunning()) wifi.loop();
}

// =============================================================================
// updateLED - WS2812B status indicator
//   Green  = all modules present, no faults
//   Amber  = some modules missing or balance inhibited
//   Red    = fault detected
//   Blue   = no modules seen yet
// =============================================================================
void updateLED()
{
#if defined(BOARD_TCAN485)
    int   n = bms.getNumModules();
    bool  f = bms.isFaultedState();
    bool  i = bms.getBalanceInhibit();

    CRGB colour;
    if (f)       colour = CRGB::Red;
    else if (n == 0) colour = CRGB::Blue;
    else if (i)  colour = CRGB::Orange;
    else         colour = CRGB::Green;

    leds[0] = colour;
    FastLED.show();
#endif // BOARD_TCAN485
}

// =============================================================================
// writeDefaults  –  populate settings with safe defaults, write to NVS
// =============================================================================
static void writeDefaults()
{
    memset(&settings, 0, sizeof(settings));
    settings.version            = EEPROM_VERSION;
    settings.canSpeed           = CAN_BAUD_RATE;
    settings.batteryID          = 1;
    settings.logLevel           = Logger::Info;
    settings.OverVSetpoint      = DEFAULT_OVER_V;
    settings.UnderVSetpoint     = DEFAULT_UNDER_V;
    settings.OverTSetpoint      = DEFAULT_OVER_T;
    settings.UnderTSetpoint     = DEFAULT_UNDER_T;
    settings.ChargeTSetpoint    = DEFAULT_CHARGE_T;
    settings.DisTSetpoint       = DEFAULT_DIS_T;
    settings.IgnoreTemp         = DEFAULT_IGNORE_TEMP;
    settings.IgnoreVolt         = DEFAULT_IGNORE_VOLT;
    settings.IgnoreTempThresh   = DEFAULT_IGNORE_TEMP_THRESH;
    settings.balanceVoltage     = DEFAULT_BALANCE_V;
    settings.balanceHyst        = DEFAULT_BALANCE_HYST;
    settings.wifiEnabled        = 0;
    settings.wifiMode           = 0;  // AP mode by default
    settings.balancingEnabled   = 0;
    strncpy(settings.wifiSSID, STA_SSID, 31);
    strncpy(settings.wifiPass,  STA_PASSWORD, 31);
    settings.numCells           = DEFAULT_NUM_CELLS;
    settings.numSeries          = BMS_NUM_SERIES;
    settings.numParallel        = BMS_NUM_PARALLEL;
    settings.socLo              = DEFAULT_SOC_LO;
    settings.socHi              = DEFAULT_SOC_HI;
    settings.canInhibitEnabled  = DEFAULT_CAN_INHIBIT;
    settings.chargerHeartbeatID = DEFAULT_CHARGER_HB_ID;
    for (int b = 0; b < MAX_CAN_BUSES; b++)
        settings.busVariant[b] = (b < kNumBuses) ? kBuses[b].defaultVariant : DEFAULT_CSC_VARIANT;
    settings.vehicleBus         = kDefaultVehicleBus;
    settings.checksum           = settingsComputeChecksum(settings);
    settingsSave(settings);
    Logger::console("Defaults written to NVS. Checksum=0x%02X", settings.checksum);
}

// =============================================================================
// sanitizeSettings
// Clamp/fix any values that could cause undefined behaviour even if the
// checksum passed (guards against old images with a stale-but-matching XOR).
// =============================================================================
static void sanitizeSettings()
{
    // Boolean flags must be 0 or 1 – a garbage byte of e.g. 0xA5 would
    // enable WiFi / balancing unexpectedly and could trip the WDT.
    settings.wifiEnabled      = settings.wifiEnabled      ? 1 : 0;
    settings.wifiMode         = settings.wifiMode <= 1    ? settings.wifiMode : 0;
    settings.balancingEnabled = settings.balancingEnabled ? 1 : 0;
    settings.canInhibitEnabled = settings.canInhibitEnabled ? 1 : 0;
    settings.IgnoreTemp       = settings.IgnoreTemp       ? 1 : 0;
    for (int b = 0; b < MAX_CAN_BUSES; b++)
        if (settings.busVariant[b] < CSC_VARIANT_MINIE || settings.busVariant[b] > CSC_VARIANT_NONE)
            settings.busVariant[b] = DEFAULT_CSC_VARIANT;   // clamps the retired value 0 too
    if (settings.vehicleBus >= MAX_CAN_BUSES) settings.vehicleBus = 0;

    // Parallel strings must be at least 1 to avoid divide-by-zero
    if (settings.numParallel == 0) settings.numParallel = BMS_NUM_PARALLEL;
    if (settings.numSeries   == 0) settings.numSeries   = BMS_NUM_SERIES;
    if (settings.numCells    == 0) settings.numCells    = DEFAULT_NUM_CELLS;

    // Voltage setpoints: reject obviously nonsensical values
    if (settings.OverVSetpoint  < 3.0f || settings.OverVSetpoint  > 4.5f)
        settings.OverVSetpoint  = DEFAULT_OVER_V;
    if (settings.UnderVSetpoint < 2.0f || settings.UnderVSetpoint > 4.0f)
        settings.UnderVSetpoint = DEFAULT_UNDER_V;
    if (settings.balanceVoltage < 3.0f || settings.balanceVoltage > 4.5f)
        settings.balanceVoltage = DEFAULT_BALANCE_V;

    // Null-terminate SSID/pass in case of partial write
    settings.wifiSSID[31] = '\0';
    settings.wifiPass[31] = '\0';
}

// =============================================================================
// loadSettings
// =============================================================================
void loadSettings()
{
    EEPROM.get(EEPROM_PAGE, settings);

    uint8_t expectedChecksum = settingsComputeChecksum(settings);
    bool versionOk  = (settings.version  == EEPROM_VERSION);
    bool checksumOk = (settings.checksum == expectedChecksum);

    if (!versionOk || !checksumOk) {
        Logger::console("NVS invalid: version=0x%02X (want 0x%02X) checksum=0x%02X (want 0x%02X). Writing defaults.",
                        settings.version,  EEPROM_VERSION,
                        settings.checksum, expectedChecksum);
        writeDefaults();
    } else {
        Logger::console("Settings OK (v0x%02X cksum=0x%02X). OV=%.2fV UV=%.2fV WiFi=%d CanInh=%d",
                        settings.version, settings.checksum,
                        settings.OverVSetpoint, settings.UnderVSetpoint,
                        settings.wifiEnabled, settings.canInhibitEnabled);
    }

    // Always sanitize after load – catches corruption that slipped past the
    // checksum (e.g. old firmware with same XOR by coincidence).
    sanitizeSettings();
}

// =============================================================================
// applySettings
// =============================================================================
void applySettings()
{
    Logger::setLoglevel((Logger::LogLevel)settings.logLevel);
    bms.setBatteryID(settings.batteryID);
    bms.setPstrings(settings.numParallel > 0 ? settings.numParallel : BMS_NUM_PARALLEL);
    bms.setSensors(settings.IgnoreTemp, settings.IgnoreVolt);
}
