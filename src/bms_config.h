#pragma once
// =============================================================================
// bms_config.h  - BMW i3 CSC BMS on LilyGo T-CAN485
//
// Target: LilyGo T-CAN485 (ESP32, 4 MB flash, SN65HVD231 CAN, MAX13487 RS485)
// CMU:    BMW i3 CSC modules via CAN bus only.
//         Tesla UART path has been removed.
//
// Credits:
//   Collin Kidder  (collin80/TeslaBMS)         - original BMS architecture, MIT
//   Tom-evnut      (Tom-evnut/BMWPhevBMS)       - BMW i3 CSC CAN protocol, MIT
//   ronaegis       (ronaegis/tesla-bms-esp32s3) - ESP32-S3 TWAI port pattern, MIT
// =============================================================================

// ---------------------------------------------------------------------------
// Pack topology defaults (overridden at runtime via serial console or WiFi)
// ---------------------------------------------------------------------------
#define BMS_NUM_SERIES           8      // BMW i3 modules in series (typical full pack)
#define BMS_NUM_PARALLEL         1      // Strings in parallel

// ---------------------------------------------------------------------------
// Module address range: BMW i3 CSC supports up to 8 modules (addresses 1-8)
// ---------------------------------------------------------------------------
#define MAX_MODULE_ADDR          8      // BMW i3 max CSC count

// ---------------------------------------------------------------------------
// BMW i3 CSC CAN IDs  --  CSC_VARIANT_BMWI3 ONLY (the native BMW i3 scheme)
//
// IMPORTANT: these IDs do NOT apply to the Mini-E or BMWI3BUS variants. Those
// use a completely different 0x080-command / 0x100-0x17F reply scheme - see the
// "Mini-E / BMWI3BUS CSC CAN IDs" block below, and the authoritative decode in
// CANManager::processRxFrame (which branches on the per-bus variant).
//
// Each CSC broadcasts three sub-frames per scan cycle:
//   0x3D1+n  cell voltages  (4 cells per sub-frame, 2 bytes each, 1 mV/bit, big-endian)
//   0x3B1+n  temperatures   (2 bytes each, 0.1 degC/bit, signed 16-bit, big-endian)
//
// Module index n = 0..7  (CSC address 1..8 maps to IDs 0x3D1..0x3D8 / 0x3B1..0x3B8)
//
// Enumeration / management frames:
//   0x0A0  broadcast commands (find unassigned, assign ID, reset)
//   0x0B0  balance reset broadcast
//   0x130  wake frame (sent by master at startup)
// ---------------------------------------------------------------------------
#define BMW_I3_CELL_BASE        0x3D1
#define BMW_I3_TEMP_BASE        0x3B1
#define BMW_I3_WAKE_ID          0x130
#define BMW_I3_CMD_ID           0x0A0
#define BMW_I3_BAL_RESET_ID     0x0B0
#define BMW_I3_CELLS_PER_MOD    12      // 12 cells per CSC module
#define BMW_I3_MAX_MODS         8       // max 8 CSC per CAN bus (static CSC ID cap)

// ---------------------------------------------------------------------------
// Multi-bus module addressing (Phase 2 of docs/MULTIBUS_PORT_PLAN.md)
// A CSC is identified by (bus, addr). Modules are stored by a flat GLOBAL index
// so aggregation loops stay single-level:  g = bus*BMW_I3_MAX_MODS + addr
// (1-based; global index 0 is the error sentinel). For a single-bus board
// (MAX_CAN_BUSES == 1) g == addr, so behaviour is identical to the old code.
// MAX_CAN_BUSES is the compile-time cap; Phase 4 raises it for SPI backends.
// ---------------------------------------------------------------------------
#if defined(BOARD_T2CAN) || defined(BOARD_T2CAN_FD)
#define MAX_CAN_BUSES           2       // native TWAI (bus 0) + SPI CAN (bus 1)
#else
#define MAX_CAN_BUSES           1       // single native TWAI (T-CAN485 etc.)
#endif
#define MAX_MODULES_TOTAL       (MAX_CAN_BUSES * BMW_I3_MAX_MODS)
#define MODULE_GINDEX(bus, addr) ((bus) * BMW_I3_MAX_MODS + (addr))

// ---------------------------------------------------------------------------
// SDO server (CANopen-style) - lets the evj55 dashboard pull cell/pack detail.
// Request-response only; responds on the vehicle bus. See SdoServer.{h,cpp} and
// evj55_contexts/BMS_SDO_CONTEXT.md for the object dictionary.
// ---------------------------------------------------------------------------
#define SDO_NODE_ID             5
#define SDO_SERVER_RX_COB       (0x600 + SDO_NODE_ID)  // 0x605  client -> BMS (request)
#define SDO_SERVER_TX_COB       (0x580 + SDO_NODE_ID)  // 0x585  BMS -> client (response)

// ---------------------------------------------------------------------------
// CAN-based charger/inverter heartbeat detection
// Balancing is paused while a charger or inverter heartbeat is not seen.
// Default ID: 0x305 (LEM CAB300 current sensor / Victron heartbeat)
// ---------------------------------------------------------------------------
#define CHARGER_TIMEOUT_MS          5000
#define DEFAULT_CHARGER_HB_ID       0x305
#define DEFAULT_CAN_INHIBIT         0     // 0 = off at factory defaults

// ---------------------------------------------------------------------------
// WiFi defaults
// ---------------------------------------------------------------------------
// Credentials + OTA password come from src/secrets.h (gitignored) if present,
// else the committed defaults below. Copy secrets.h.template -> secrets.h and
// fill in real values; the #ifndef fallbacks keep the build working without it.
#if __has_include("secrets.h")
  #include "secrets.h"
#endif
#ifndef WIFI_SSID_DEFAULT
  #define WIFI_SSID_DEFAULT     "BMWI3BMS"
#endif
#ifndef WIFI_PASS_DEFAULT
  #define WIFI_PASS_DEFAULT     "bmwpack1"
#endif
#ifndef OTA_HOSTNAME
  #define OTA_HOSTNAME          "i3bms"      // ArduinoOTA mDNS name -> i3bms.local
#endif
#ifndef OTA_PASSWORD
  #define OTA_PASSWORD          "bmwpack1"   // override in secrets.h
#endif
#define WIFI_AP_MODE            true

// ---------------------------------------------------------------------------
// CSC variant selection
// ---------------------------------------------------------------------------
#define CSC_VARIANT_BMWI3       0   // BMW i3 CSC  (0x3D1-0x3D8 / 0x3B1-0x3B8)
#define CSC_VARIANT_MINIE       1   // Mini-E CSC  (0x080 cmd / 0x0A0-0x15F cells / 0x170-0x17F temps)
#define CSC_VARIANT_BMWI3BUS    2   // BMW i3 bus CSC (0x080 cmd / 0x100-0x15F cells / 0x170-0x17F temps)
#define CSC_VARIANT_NONE        3   // vehicle-only bus: no CSCs, skip all CSC frame decode
#define DEFAULT_CSC_VARIANT     CSC_VARIANT_BMWI3

// ---------------------------------------------------------------------------
// Mini-E / BMWI3BUS CSC CAN IDs  (CSC_VARIANT_MINIE / CSC_VARIANT_BMWI3BUS)
//
// Both are POLLED variants: the master sends command frames on 0x080-0x08F
// (MINIE_CMD_BASE), CSCs reply with cell/temp/status frames whose LOW nibble is
// the module address (capped at 8 modules/bus by BMW_I3_MAX_MODS). They share
// the 0x080 command base and the 0x170-0x17F temperature range. Despite the
// family resemblance the two are NOT interchangeable - the cell frame TYPE field
// and the cell ENCODING differ:
//
//   MINIE    : type = (id & 0x0F0) >> 4; cells in type 2..5 (ids 0x120-0x15F),
//              3 cells/frame, value = lo + (hi & 0x3F) * 256 mV (hi < 0x40 gate).
//              Temps 0x170-0x17F: data[0], data[1] each minus 40 degC.
//   BMWI3BUS : type = (id & 0x1F0) >> 4; cells in type 0x12..0x15 (0x120-0x15F),
//              3 cells/frame, value = little-endian 16-bit raw mV (0 < v < 5000).
//              0x17N (type 0x17) = 4 NTC temps (val-40); 0x16N raw NTC; 0x10N HB.
//
// Because their cell IDs OVERLAP (both 0x120-0x15F) with different encodings, a
// single bus cannot carry both - pick one variant per bus (CANx_VARIANT=n).
// Authoritative decode lives in CANManager::processRxFrame; keep it the source
// of truth and treat this block as a summary.
//
// NOTE: 0x130 is both the BMW i3 (native) wake frame AND, here, a module cells
//       frame. In Mini-E/BMWI3BUS mode we do NOT send 0x130 as a wake frame.
// ---------------------------------------------------------------------------
#define MINIE_CELL_BASE         0x0A0   // Mini-E: lowest cell frame ID
#define BMWI3BUS_CELL_BASE      0x100   // BMWI3BUS: lowest cell frame ID
#define MINIE_CELL_MAX          0x15F   // Mini-E: highest cell frame ID
#define BMWI3BUS_FRAME_MAX      0x1FF   // BMWI3BUS: covers 0x100-0x1FF (cells/temp/status)
#define MINIE_TEMP_BASE         0x170   // Mini-E temperature frames
#define MINIE_TEMP_MAX          0x17F
#define MINIE_CMD_BASE          0x080   // TX command base (both variants)
#define MINIE_CELLS_PER_MOD     12      // 12 cells per module, 3 per sub-frame

// ---------------------------------------------------------------------------
// NVS / settings version.  Bump whenever EEPROMSettings layout changes.
// A mismatch triggers a factory-default reset on boot.
// ---------------------------------------------------------------------------
#define EEPROM_VERSION          0x24    // bumped: per-bus busVariant[] + vehicleBus (Phase 3)
#define EEPROM_PAGE             0

// ---------------------------------------------------------------------------
// Cell voltage / temperature defaults
// ---------------------------------------------------------------------------
#define DEFAULT_OVER_V          4.20f
#define DEFAULT_UNDER_V         3.00f
#define DEFAULT_OVER_T          55.0f
#define DEFAULT_UNDER_T        -20.0f
#define DEFAULT_CHARGE_T        45.0f
#define DEFAULT_DIS_T          -20.0f
#define DEFAULT_BALANCE_V       4.10f
#define DEFAULT_BALANCE_HYST    0.02f
#define DEFAULT_IGNORE_VOLT     0.0f    // BMW i3 cells: no unpopulated cells, set 0
#define DEFAULT_IGNORE_TEMP     0
#define DEFAULT_IGNORE_TEMP_THRESH  -70.0f

// BMW i3 SoC calibration (per-module voltage range)
// Typical i3 cell: 2.5V (empty) to 4.15V (full), 12 cells per module
// Per-module range: 30.0V - 49.8V
#define DEFAULT_NUM_CELLS       12
#define DEFAULT_SOC_LO          30.0f   // V per module at 0%  SoC
#define DEFAULT_SOC_HI          49.8f   // V per module at 100% SoC

// ---------------------------------------------------------------------------
// Serial port
// ---------------------------------------------------------------------------
#include <Arduino.h>
#define SERIALCONSOLE   Serial   // USB via CH9102

// ---------------------------------------------------------------------------
// EEPROMSettings struct
// Stored in ESP32 NVS via arduino-esp32 EEPROM emulation.
// ---------------------------------------------------------------------------
#include <EEPROM.h>
typedef struct {
    uint8_t  version;
    uint8_t  checksum;
    uint32_t canSpeed;
    uint8_t  batteryID;
    uint8_t  logLevel;
    float    OverVSetpoint;
    float    UnderVSetpoint;
    float    OverTSetpoint;
    float    UnderTSetpoint;
    float    ChargeTSetpoint;
    float    DisTSetpoint;
    uint8_t  IgnoreTemp;
    float    IgnoreVolt;
    float    balanceVoltage;
    float    balanceHyst;
    float    IgnoreTempThresh;
    uint8_t  wifiEnabled;
    uint8_t  balancingEnabled;
    char     wifiSSID[32];
    char     wifiPass[32];
    uint8_t  wifiMode;     // 0=AP, 1=STA
    uint8_t  numCells;       // cells per module (always 12 for BMW i3)
    uint8_t  numSeries;      // modules in series
    uint8_t  numParallel;    // strings in parallel
    float    socLo;          // V per module at 0% SoC
    float    socHi;          // V per module at 100% SoC
    // CAN-based charger inhibit
    uint8_t  canInhibitEnabled;
    uint32_t chargerHeartbeatID;
    uint8_t  batteryID_u8;   // redundant field kept for struct padding alignment
    // Per-bus CSC protocol (0=BMW i3, 1=Mini-E, 2=BMWI3BUS, 3=none). busVariant[0]
    // sits where the old scalar CSCvariant was. vehicleBus = index of the bus that
    // carries vehicle-facing traffic (Victron/SimpBMS summary TX, SDO, charger HB).
    uint8_t  busVariant[MAX_CAN_BUSES];
    uint8_t  vehicleBus;
} EEPROMSettings;

// ---------------------------------------------------------------------------
// settingsSave()
// Always call this instead of raw EEPROM.put()+commit().
// Updates the XOR checksum before writing so loadSettings() can detect
// corruption or partial writes on the next boot.
// ---------------------------------------------------------------------------
inline uint8_t settingsComputeChecksum(const EEPROMSettings &s)
{
    const uint8_t *p    = reinterpret_cast<const uint8_t *>(&s);
    const uint8_t *end  = p + sizeof(EEPROMSettings);
    const uint8_t *skip = reinterpret_cast<const uint8_t *>(&s.checksum);
    uint8_t xorSum = 0;
    for (; p < end; ++p) { if (p != skip) xorSum ^= *p; }
    return xorSum;
}
inline void settingsSave(EEPROMSettings &s)
{
    s.checksum = settingsComputeChecksum(s);
    EEPROM.put(EEPROM_PAGE, s);
    EEPROM.commit();
}
