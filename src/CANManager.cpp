// =============================================================================
// CANManager.cpp  - BMW i3 CSC BMS on LilyGo T-CAN485
// =============================================================================
#include "CANManager.h"
#include "bms_config.h"
#include "pin_config.h"
#include "board_config.h"
#include "BMSModuleManager.h"
#include "Logger.h"
#include "WiFiManager.h"
#include "CRC8.h"

extern BMSModuleManager bms;
extern EEPROMSettings   settings;

CANManager::CANManager()
    : running(false),
      lastChargerSeen(0), canCurrentA(0.0f),
      externalDeviceSeen(false), lastRxMs(0),
      unassignedSeen(false)
{
    memset(i3data, 0, sizeof(i3data));
    memset(i3acc,  0, sizeof(i3acc));
    memset(unassignedDMC, 0, sizeof(unassignedDMC));
    for (int b = 0; b < MAX_CAN_BUSES; b++) {
        backends[b]        = nullptr;
        rxTaskHandles[b]   = nullptr;
        rxCtx[b].self      = this;
        rxCtx[b].bus       = b;
        miniE_nextmes[b]   = 0;
        miniE_mescycle[b]  = 0;
        miniE_testcycle[b] = 0;
        bmwI3Bus_counter[b] = 0;
    }
}

bool CANManager::begin()
{
    // Bring up one backend per entry in the compile-time board table. Classic
    // ESP32 has a single native TWAI controller, so only the first CAN_TWAI bus
    // uses it; a second TWAI entry is rejected. MCP2515 (SPI) arrives in 4b.
    bool anyUp    = false;
    bool twaiUsed = false;
    for (int b = 0; b < kNumBuses; b++) {
        const CanBusDef &def = kBuses[b];
        if (def.transport == CAN_TWAI) {
            if (twaiUsed) {
                Logger::error("CAN%d: second TWAI bus unsupported (one controller)", b);
                continue;
            }
            backends[b] = &twaiBackend;
            twaiUsed    = true;
        } else if (def.transport == CAN_MCP2515) {
#if MAX_CAN_BUSES > 1
            backends[b] = &mcpBackend[b];
#else
            Logger::error("CAN%d: MCP2515 requires MAX_CAN_BUSES>1", b);
            continue;
#endif
        } else if (def.transport == CAN_MCP2518FD) {
#if MAX_CAN_BUSES > 1
            backends[b] = &mcp2518Backend[b];
#else
            Logger::error("CAN%d: MCP2518FD requires MAX_CAN_BUSES>1", b);
            continue;
#endif
        } else {
            Logger::error("CAN%d: unknown transport %d", b, (int)def.transport);
            continue;
        }
        CanBackendConfig cfg = {};
        cfg.txPin   = def.txPin;
        cfg.rxPin   = def.rxPin;
        cfg.baud    = def.baud;
        cfg.csPin   = def.csPin;
        cfg.intPin  = def.intPin;
        cfg.sckPin  = def.sckPin;
        cfg.misoPin = def.misoPin;
        cfg.mosiPin = def.mosiPin;
        cfg.oscFreq = def.oscFreq;
        if (!backends[b]->begin(cfg)) {   // backend logs the specific failure
            backends[b] = nullptr;
            continue;
        }
        if (def.transport == CAN_TWAI)
            Logger::info("CAN%d started (TWAI): TX=GPIO%d RX=GPIO%d %ukbps",
                         b, def.txPin, def.rxPin, (unsigned)(def.baud / 1000));
        else
            Logger::info("CAN%d started (%s): CS=GPIO%d INT=GPIO%d %ukbps",
                         b, def.transport == CAN_MCP2518FD ? "MCP2518FD" : "MCP2515",
                         def.csPin, def.intPin, (unsigned)(def.baud / 1000));
        anyUp = true;
    }
    if (!anyUp) return false;

    running  = true;
    lastRxMs = 0;   // disarm the liveness watchdog until the first frame arrives
    for (int b = 0; b < kNumBuses; b++) {
        if (!backends[b]) continue;
        char name[12];
        snprintf(name, sizeof(name), "CAN_RX%d", b);
        xTaskCreatePinnedToCore(rxTaskFn, name, 4096, &rxCtx[b], 5, &rxTaskHandles[b], 0);
    }
    // Wake CSCs on each native-i3 / Mini-E bus (BMWI3BUS and NONE do not wake).
    for (int b = 0; b < kNumBuses; b++) {
        if (!backends[b]) continue;
        uint8_t v = settings.busVariant[b];
        if (v != CSC_VARIANT_BMWI3BUS && v != CSC_VARIANT_NONE)
            sendI3WakeFrame(b);
    }
    return true;
}

void CANManager::end()
{
    if (!running) return;
    running = false;
    for (int b = 0; b < MAX_CAN_BUSES; b++)
        if (rxTaskHandles[b]) { vTaskDelete(rxTaskHandles[b]); rxTaskHandles[b] = nullptr; }
    // Each bus references a distinct backend (one TWAI max, rest SPI), so ending
    // per non-null pointer never double-ends the same controller.
    for (int b = 0; b < MAX_CAN_BUSES; b++)
        if (backends[b]) { backends[b]->end(); backends[b] = nullptr; }
    Logger::info("CAN stopped");
}

bool CANManager::isRunning() const { return running; }

uint32_t CANManager::getLastRxMs() const { return lastRxMs; }

void CANManager::rxTaskFn(void *param)
{
    RxCtx       *ctx     = (RxCtx *)param;
    CANManager  *self    = ctx->self;
    int          bus     = ctx->bus;
    ICanBackend *backend = self->backends[bus];
    CanFrame     frame;
    while (self->running) {
        if (backend->receive(frame, 100)) {
            self->lastRxMs = millis();   // liveness heartbeat for main-loop watchdog
            self->processRxFrame(bus, frame);
        } else {
            // Receive timeout: let the backend handle transport-level recovery
            // (e.g. TWAI bus-off). On a recovery we reset the per-bus application
            // state that the fresh controller invalidates.
            switch (backend->poll()) {
                case CanPollResult::Recovered:
                    self->bmwI3Bus_counter[bus] = 0;
                    for (int m = 0; m < I3_MAX_MODS; m++)
                        self->i3data[bus][m].lastSeenMs = 0;
                    self->lastRxMs = 0;   // grace period: re-arm only after RX resumes
                    break;
                case CanPollResult::Dead:
                    self->running = false;
                    break;
                case CanPollResult::Idle:
                    break;
            }
        }
    }
    vTaskDelete(nullptr);
}

void CANManager::processRxFrame(int bus, const CanFrame &msg)
{
    uint32_t id  = msg.id;
    uint8_t  dlc = msg.len;
    uint8_t  v   = settings.busVariant[bus];   // this bus's CSC protocol

    // Charger heartbeat - only counts on the vehicle bus
    if (bus == settings.vehicleBus &&
        (id == settings.chargerHeartbeatID || id == 0x305 || id == 0x306)) {
        lastChargerSeen    = millis();
        externalDeviceSeen = true;
        if ((id == 0x305 || id == 0x306) && dlc >= 2) {
            int16_t raw = (int16_t)((msg.data[0] << 8) | msg.data[1]);
            canCurrentA = raw * 0.1f;
        }
    }

    // SDO server request (CANopen) - vehicle bus only. Responds on 0x585.
    if (bus == settings.vehicleBus && id == SDO_SERVER_RX_COB) {
        externalDeviceSeen = true;
        sdoServer.handleRequest(msg.data, dlc);
        return;
    }

    // BMW i3 cell voltage frames 0x3D1..0x3D8 (native BMWi3 variant only)
    if (v == CSC_VARIANT_BMWI3 &&
        id >= BMW_I3_CELL_BASE && id <= (BMW_I3_CELL_BASE + BMW_I3_MAX_MODS - 1)) {
        int mod = (int)(id - BMW_I3_CELL_BASE) + 1;
        if (mod < 1 || mod >= I3_MAX_MODS) return;
        uint8_t sf = (dlc >= 8) ? (msg.data[7] & 0x03) : 0;
        int     base = sf * 4;
        for (int c = 0; c < 4 && (base + c) < 12; c++) {
            uint16_t raw = ((uint16_t)msg.data[c * 2] << 8) | msg.data[c * 2 + 1];
            i3acc[bus][mod].cells[base + c] = raw * 0.001f;
        }
        i3acc[bus][mod].framesRx |= (1 << sf);
        if (i3acc[bus][mod].framesRx == 0x07) {
            memcpy(i3data[bus][mod].cellV, i3acc[bus][mod].cells, sizeof(i3acc[bus][mod].cells));
            i3data[bus][mod].fresh      = true;
            i3data[bus][mod].lastSeenMs = millis();
            i3acc[bus][mod].framesRx    = 0;
        }
        return;
    }

    // BMW i3 temperature frames 0x3B1..0x3B8 (native BMWi3 variant only)
    if (v == CSC_VARIANT_BMWI3 &&
        id >= BMW_I3_TEMP_BASE && id <= (BMW_I3_TEMP_BASE + BMW_I3_MAX_MODS - 1)) {
        int mod = (int)(id - BMW_I3_TEMP_BASE) + 1;
        if (mod < 1 || mod >= I3_MAX_MODS || dlc < 4) return;
        int16_t t1 = (int16_t)((msg.data[0] << 8) | msg.data[1]);
        int16_t t2 = (int16_t)((msg.data[2] << 8) | msg.data[3]);
        i3data[bus][mod].temp[0]    = t1 * 0.1f;
        i3data[bus][mod].temp[1]    = t2 * 0.1f;
        i3data[bus][mod].lastSeenMs = millis();
        return;
    }

    // BMW i3 enumeration reply 0x4A0 (native BMWi3 variant only)
    if (v == CSC_VARIANT_BMWI3 && id == 0x4A0 && dlc >= 8) {
        memcpy(unassignedDMC, msg.data, 8);
        unassignedSeen = true;
        Logger::info("CAN: unassigned CSC DMC: %02X %02X %02X %02X %02X %02X %02X %02X",
                     msg.data[0], msg.data[1], msg.data[2], msg.data[3],
                     msg.data[4], msg.data[5], msg.data[6], msg.data[7]);
        return;
    }

    // ==========================================================================
    // BMW i3 CSC (BMWI3BUS variant) - confirmed protocol from SME capture
    //
    // Frame ID structure: upper byte = type, lower nibble = module address (0-based)
    //   0x10N = CSC heartbeat/status (N = module addr)
    //   0x11N = CSC init/ack
    //   0x12N = cells 1-3   (LE 16-bit, 1mV/bit, D7=0, D8=CRC)
    //   0x13N = cells 4-6
    //   0x14N = cells 7-9
    //   0x15N = cells 10-12
    //   0x16N = raw NTC ADC values (3x LE 16-bit thermistors, D7=0, D8=CRC)
    //   0x17N = status2: D1-D4 = NTC cell temps (val-40 degC); D5 = CSC IC temp
    //   0x1CN = balance/fault status flags
    //   0x1DN = additional status flags
    // ==========================================================================
    if (v == CSC_VARIANT_BMWI3BUS &&
        id >= BMWI3BUS_CELL_BASE && id <= 0x1FF)
    {
        int mod_addr = (int)(id & 0x00F);         // lower nibble = module address
        int type     = (int)(id & 0x1F0) >> 4;   // bits[7:4] = frame type
        int mod      = mod_addr + 1;              // 1-based slot
        if (mod < 1 || mod >= I3_MAX_MODS) return;

        // Cell voltage frames: type 0x12-0x15, 3 cells each, LE 16-bit, 1mV/bit
        if (type >= 0x12 && type <= 0x15 && dlc >= 6) {
            int sub  = type - 0x12;  // 0=cells1-3, 1=cells4-6, 2=cells7-9, 3=cells10-12
            int base = sub * 3;
            for (int c = 0; c < 3; c++) {
                uint16_t raw = (uint16_t)msg.data[c * 2] |
                               ((uint16_t)msg.data[c * 2 + 1] << 8);
                if (raw > 0 && raw < 5000) {
                    i3acc[bus][mod].cells[base + c] = raw * 0.001f;
                }
            }
            i3acc[bus][mod].framesRx |= (1 << sub);
            if (i3acc[bus][mod].framesRx == 0x0F) {
                memcpy(i3data[bus][mod].cellV, i3acc[bus][mod].cells, sizeof(i3acc[bus][mod].cells));
                i3data[bus][mod].fresh      = true;
                i3data[bus][mod].lastSeenMs = millis();
                i3acc[bus][mod].framesRx    = 0;
                Logger::debug("CAN RX: mod %d cells updated (%.3fV avg)",
                              mod, (i3data[bus][mod].cellV[0] + i3data[bus][mod].cellV[11]) / 2.0f);
            }
            return;
        }

        // Status2 frame, type 0x17: D1-D4 (data[0..3]) are the module's NTC cell
        // thermistors, each (value - 40) degC — all read ~ambient when cold-
        // soaked. D5 (data[4]) is the CSC's own IC/board temperature (self-heats,
        // varies per module); reading it as the cell temp was the long-standing
        // "wrong bitfield" bug. Report coolest/warmest of the real NTCs.
        if (type == 0x17 && dlc >= 4) {
            int tmin = 127, tmax = -128;
            for (int i = 0; i < 4; i++) {
                int t = (int)msg.data[i] - 40;
                if (t < tmin) tmin = t;
                if (t > tmax) tmax = t;
            }
            i3data[bus][mod].temp[0]    = (float)tmin;   // coolest NTC
            i3data[bus][mod].temp[1]    = (float)tmax;   // warmest NTC
            i3data[bus][mod].lastSeenMs = millis();
            return;
        }

        // Raw NTC ADC frame: type 0x16 — store for diagnostics
        if (type == 0x16 && dlc >= 6) {
            memcpy(i3data[bus][mod].dmcBytes, msg.data, 6);
            return;
        }

        // Heartbeat: type 0x10 — keep module alive timestamp
        if (type == 0x10) {
            i3data[bus][mod].lastSeenMs = millis();
            return;
        }

        return;
    }

    // Mini-E cell voltage frames: 0x0A0-0x15F
    // Lower nibble = module (1-based), upper nibble = sub-frame type
    //   0x0N0 = error/balance status
    //   0x0N2 = cells 0-2
    //   0x0N3 = cells 3-5
    //   0x0N4 = cells 6-8
    //   0x0N5 = cells 9-11
    if (v == CSC_VARIANT_MINIE &&
        id >= MINIE_CELL_BASE && id <= MINIE_CELL_MAX)
    {
        int mod_addr = (int)(id & 0x00F);          // module number 1..8
        int type     = (int)((id & 0x0F0)>>4);     // sub-frame type
        int mod      = mod_addr + 1;
        int sub = -1;

        if (mod < 1 || mod >= I3_MAX_MODS) return;

        if (type < 6 && type > 1)
            sub = type-2;    // 0x20>>4-2 = 0

        if (sub >= 0 && dlc >= 6) {
            int base = sub * 3;
            for (int c = 0; c < 3; c++) {
                uint8_t lo = msg.data[c * 2];
                uint8_t hi = msg.data[c * 2 + 1];
                if (hi < 0x40) {
                    i3acc[bus][mod].cells[base + c] = float(lo + (hi & 0x3F) * 256) / 1000.0f;
                }
            }
            i3acc[bus][mod].framesRx |= (1 << sub);
            if (i3acc[bus][mod].framesRx == 0x0F) {
                memcpy(i3data[bus][mod].cellV, i3acc[bus][mod].cells, sizeof(i3acc[bus][mod].cells));
                i3data[bus][mod].fresh      = true;
                i3data[bus][mod].lastSeenMs = millis();
                i3acc[bus][mod].framesRx    = 0;
            }
        }
        return;
    }

    // Mini-E temperature frames: 0x170..0x17F
    if (v == CSC_VARIANT_MINIE &&
        id >= MINIE_TEMP_BASE && id <= MINIE_TEMP_MAX)
    {
        int mod = (int)(id & 0x00F) + 1;
        if (mod < 1 || mod >= I3_MAX_MODS || dlc < 2) return;
        i3data[bus][mod].temp[0]    = (float)msg.data[0] - 40.0f;
        i3data[bus][mod].temp[1]    = (float)msg.data[1] - 40.0f;
        i3data[bus][mod].lastSeenMs = millis();
        return;
    }

    // Any frame outside the CSC range means an external device (inverter/charger)
    // is present that will ACK our Victron summary frames.
    if (bus == settings.vehicleBus && (id < 0x080 || id > 0x1FF)) externalDeviceSeen = true;
    wifiLogCAN(id, (uint8_t *)msg.data, dlc);
}

bool  CANManager::getChargerActive() const {
    if (lastChargerSeen == 0) return false;
    return (millis() - lastChargerSeen) < CHARGER_TIMEOUT_MS;
}
float CANManager::getCanCurrentA()    const { return canCurrentA; }
bool  CANManager::hasExternalDevice() const { return externalDeviceSeen; }

uint32_t CANManager::getI3LastSeen(int bus, int addr) const {
    if (bus < 0 || bus >= MAX_CAN_BUSES) return 0;
    if (addr < 1 || addr >= I3_MAX_MODS)  return 0;
    return i3data[bus][addr].lastSeenMs;
}

bool CANManager::getI3SlaveData(int bus, int addr, I3SlaveData &out)
{
    if (bus < 0 || bus >= MAX_CAN_BUSES) return false;
    if (addr < 1 || addr >= I3_MAX_MODS)  return false;
    out = i3data[bus][addr];
    i3data[bus][addr].fresh = false;
    return out.lastSeenMs > 0;
}

bool           CANManager::hasUnassignedCSC()    const { return unassignedSeen; }
void           CANManager::clearUnassignedFlag()       { unassignedSeen = false; }
const uint8_t* CANManager::getUnassignedDMC()    const { return unassignedDMC; }

void CANManager::sendI3WakeFrame(int bus)
{
    uint8_t data[8] = {0};
    sendFrame(bus, BMW_I3_WAKE_ID, data, 8);
    Logger::info("CAN%d: i3 wake frame sent (0x%03X)", bus, BMW_I3_WAKE_ID);
}

void CANManager::sendI3FindUnassigned(int bus)
{
    uint8_t data[8] = {0x37, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    Logger::debug("CAN%d: i3 find-unassigned sent", bus);
}

void CANManager::sendI3AssignID(uint8_t newID, const uint8_t dmcBytes[8], int bus)
{
    uint8_t data[8];
    data[0] = 0x12; data[1] = 0xAB;
    memcpy(&data[2], dmcBytes, 4);
    data[6] = 0xFF; data[7] = 0xFF;
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    delay(30);

    data[1] = 0xBA;
    memcpy(&data[2], dmcBytes + 4, 4);
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    delay(10);

    memset(data, 0xFF, 8);
    data[0] = 0x5B; data[1] = newID;
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    delay(10);

    memset(data, 0xFF, 8);
    data[0] = 0x37; data[1] = newID;
    sendFrame(bus, BMW_I3_CMD_ID, data, 8);
    Logger::info("CAN%d: i3 assigned ID %d", bus, newID);
}

void CANManager::sendI3ResetAllIDs(uint8_t maxID, int bus)
{
    uint8_t data[8] = {0xA1, 0x00, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
    for (uint8_t id = 0; id <= maxID; id++) {
        data[1] = id;
        sendFrame(bus, BMW_I3_CMD_ID, data, 8);
        delay(2);
    }
    Logger::info("CAN%d: i3 ID reset broadcast (0..%d)", bus, maxID);
}

void CANManager::sendI3BalanceReset(int bus)
{
    uint8_t data[8] = {0xFF, 0x00, 0xCD, 0xA2, 0x00, 0x00, 0x00, 0x00};
    sendFrame(bus, BMW_I3_BAL_RESET_ID, data, 8);
    Logger::info("CAN%d: i3 balance reset sent", bus);
}

// =============================================================================
// Mini-E support (CSC_VARIANT_MINIE)
// =============================================================================

// CRC8 finalxor table from reference implementation (Tom-evnut/BMWPhevBMS)
static const uint8_t miniE_finalxor[12] = {
    0xCF, 0xF5, 0xBB, 0x81, 0x27, 0x1D, 0x53, 0x69, 0x02, 0x38, 0x76, 0x4C
};

uint8_t CANManager::miniEChecksum(uint32_t msgId, const uint8_t *buf, uint8_t len, uint8_t idx)
{
    static CRC8 crc8;
    static bool crc8_init = false;
    if (!crc8_init) { crc8.begin(); crc8_init = true; }
    uint8_t canmes[11];
    canmes[0] = (msgId >> 8) & 0xFF;
    canmes[1] =  msgId       & 0xFF;
    int meslen = len + 1;
    for (int i = 0; i < len - 1; i++) canmes[i + 2] = buf[i];
    return crc8.get_crc8(canmes, meslen, miniE_finalxor[idx % 12]);
}

void CANManager::sendMiniECommand(int bus)
{
    if (!running) return;

    if (miniE_mescycle[bus] > 0x0F) miniE_mescycle[bus] = 0;

    if (miniE_nextmes[bus] >= 0x0C) {
        miniE_nextmes[bus] = 0;
        if (miniE_testcycle[bus] < 4) miniE_testcycle[bus]++;
    }

    uint32_t msgId = MINIE_CMD_BASE | miniE_nextmes[bus];
    uint8_t buf[8] = {0};

    buf[0] = 0x68; buf[1] = 0x10;
    buf[2] = 0x00;

    if (miniE_testcycle[bus] < 3) {
        buf[3] = 0x00; buf[4] = 0x00;
    } else {
        buf[3] = 0x50;
        buf[4] = 0x00;
    }
    buf[5] = 0x00;
    buf[6] = miniE_mescycle[bus] << 4;
    if (miniE_testcycle[bus] == 2) buf[6] |= 0x04;
    buf[7] = miniEChecksum(msgId, buf, 8, miniE_nextmes[bus]);

    sendFrame(bus, msgId, buf, 8);

    miniE_mescycle[bus]++;
    miniE_nextmes[bus]++;
}

// =============================================================================
// BMWI3BUS TX command (CSC_VARIANT_BMWI3BUS)
//
// Confirmed SME TX format from CAN capture:
//   IDs:  0x080-0x087 (one per CSC slot, addresses 0-7)
//   Data: C7 10 00 [D4] 20 00 [counter] [CRC]
//   CRC:  CRC8 poly=0x1D init=0xFF, input=[0x00, id_lo, D1-D7],
//         XOR result with miniE_finalxor[slot]
//
// Init sequence (D4 progression, first 4 cycles):
//   Cycle 0: D4=0x00, counter=0x10
//   Cycle 1: D4=0x00, counter=0x20
//   Cycle 2: D4=0x00, counter=0x34
//   Cycle 3: D4=0x10, counter=0x40
//   Cycle 4+: D4=0x50, counter increments 0x10 per cycle (steady state)
// =============================================================================
void CANManager::sendBMWI3BUSCommand(int bus)
{
    if (!running) return;

    uint8_t d4;
    uint8_t counter;

    // Init sequence: 4 special cycles before steady state
    static const uint8_t init_d4[4]      = { 0x00, 0x00, 0x00, 0x10 };
    static const uint8_t init_counter[4] = { 0x10, 0x20, 0x34, 0x40 };

    uint16_t ctr = bmwI3Bus_counter[bus];
    if (ctr < 4) {
        // Still in init sequence
        d4      = init_d4[ctr];
        counter = init_counter[ctr];
    } else {
        // Steady state: D4=0x50, counter runs 0x50, 0x60, ... wrapping
        d4      = 0x50;
        counter = 0x40 + ((ctr - 3) * 0x10) & 0xFF;
    }

    for (uint8_t slot = 0; slot < 8; slot++) {
        uint32_t msgId = MINIE_CMD_BASE | slot;
        uint8_t buf[8];
        buf[0] = 0xC7;
        buf[1] = 0x10;
        buf[2] = 0x00;
        buf[3] = d4;
        buf[4] = 0x20;
        buf[5] = 0x00;
        buf[6] = counter;
        buf[7] = miniEChecksum(msgId, buf, 8, slot);
        sendFrame(bus, msgId, buf, 8);
    }

    bmwI3Bus_counter[bus]++;
}

void CANManager::sendFrame(int bus, uint32_t id, const uint8_t *data, uint8_t len, bool extended)
{
    if (!running) return;
    if (bus < 0 || bus >= MAX_CAN_BUSES || !backends[bus]) return;

    CanFrame f;
    f.id       = id;
    f.extended = extended;
    f.len      = (len <= 8) ? len : 8;
    memset(f.data, 0, sizeof(f.data));
    memcpy(f.data, data, f.len);

    // transmit() returns false only if the controller was not in a transmittable
    // state (e.g. bus-off) - in which case nothing went out, so skip the WiFi
    // log too, matching the pre-refactor early-return behaviour.
    if (!backends[bus]->transmit(f)) return;
    wifiLogCAN(id, f.data, f.len);
}

// Stop transmitting the pack-derived SimpBMS frames (0x373 cell summary,
// 0x355 SoC, 0x356 V/I/T) once the pack data is older than this. A brief CAN
// bus-off blip recovers well within this window, so consumers ride through it
// on last-good; a genuine prolonged loss goes silent and lets their staleness
// watchdogs grey out honestly instead of us freezing a stale value on the bus.
static constexpr uint32_t PACK_STALE_TX_MS = 3000;

void CANManager::sendBatterySummary()
{
    if (!running) return;
    const int vbus = settings.vehicleBus;   // Victron/SimpBMS frames go on the vehicle bus
    float packV   = bms.getPackVoltage();
    float lowC    = bms.getLowCellVolt();
    float highC   = bms.getHighCellVolt();
    float avgT    = bms.getAvgTemperature();
    bool  faulted = bms.isFaultedState();
    bool  packStale = (bms.packDataAgeMs() > PACK_STALE_TX_MS);
    int   ns      = settings.numSeries > 0 ? settings.numSeries : BMS_NUM_SERIES;
    float socRange = settings.socHi - settings.socLo;
    float socPer  = 0.0f;
    if (socRange > 0.01f && ns > 0) {
        socPer = ((packV / (float)ns) - settings.socLo) / socRange * 100.0f;
        if (socPer > 100.0f) socPer = 100.0f;
        if (socPer < 0.0f)   socPer = 0.0f;
    }
    uint8_t data[8];
    // -------------------------------------------------------------------------
    // 0x373 - Extended SimpBMS cell/temp summary (zombieverter format)
    // bytes 0-1: min cell mV  bytes 2-3: max cell mV
    // bytes 4-5: min temp K   bytes 6-7: max temp K
    // Temperature encoding: Kelvin = C + 273  (zombieverter decodes as raw - 273)
    // Only sent when an external device is present to ACK the frame.
    // -------------------------------------------------------------------------
    uint16_t loMV  = (uint16_t)(lowC  * 1000.0f);
    uint16_t hiMV  = (uint16_t)(highC * 1000.0f);
    uint16_t minTK = (uint16_t)(bms.getLowTemperature()  + 273.0f);
    uint16_t maxTK = (uint16_t)(bms.getHighTemperature() + 273.0f);
    memset(data, 0, 8);
    data[0]=loMV&0xFF;  data[1]=(loMV>>8)&0xFF;
    data[2]=hiMV&0xFF;  data[3]=(hiMV>>8)&0xFF;
    data[4]=minTK&0xFF; data[5]=(minTK>>8)&0xFF;
    data[6]=maxTK&0xFF; data[7]=(maxTK>>8)&0xFF;
    if (!packStale) sendFrame(vbus, 0x373, data, 8);

    // 0x351
    int16_t cvh = (int16_t)(settings.OverVSetpoint  * ns * 10.0f);
    int16_t cvl = (int16_t)(settings.UnderVSetpoint * ns * 10.0f);
    int16_t ccl = 500, dcl = 1000;
    data[0]=cvh&0xFF; data[1]=(cvh>>8)&0xFF; data[2]=ccl&0xFF; data[3]=(ccl>>8)&0xFF;
    data[4]=dcl&0xFF; data[5]=(dcl>>8)&0xFF; data[6]=cvl&0xFF; data[7]=(cvl>>8)&0xFF;
    sendFrame(vbus, 0x351, data, 8);
    // 0x355
    uint16_t soc16 = (uint16_t)socPer; uint16_t soh = 100;
    uint32_t socEx = (uint32_t)(socPer * 100.0f);
    memset(data,0,8);
    data[0]=soc16&0xFF; data[1]=(soc16>>8)&0xFF; data[2]=soh&0xFF; data[3]=(soh>>8)&0xFF;
    data[4]=socEx&0xFF; data[5]=(socEx>>8)&0xFF; data[6]=(socEx>>16)&0xFF; data[7]=(socEx>>24)&0xFF;
    if (!packStale) sendFrame(vbus, 0x355, data, 8);
    // 0x356
    int16_t pv10=(int16_t)(packV*100.0f), curr10=(int16_t)(canCurrentA*10.0f), t10=(int16_t)(avgT*10.0f);
    memset(data,0,8);
    data[0]=pv10&0xFF; data[1]=(pv10>>8)&0xFF; data[2]=curr10&0xFF; data[3]=(curr10>>8)&0xFF;
    data[4]=t10&0xFF;  data[5]=(t10>>8)&0xFF;
    if (!packStale) sendFrame(vbus, 0x356, data, 8);
    // 0x35A
    memset(data,0,8);
    if (highC > settings.OverVSetpoint  - 0.05f) data[0] |= 0x04;
    if (lowC  < settings.UnderVSetpoint + 0.05f) data[0] |= 0x08;
    if (faulted) data[1] |= 0x04;
    sendFrame(vbus, 0x35A, data, 8);
    // 0x35E
    const char *mfr = "BMWI3BMS"; memset(data,0x20,8);
    for (int i=0;i<8;i++) data[i]=mfr[i];
    sendFrame(vbus, 0x35E, data, 8);
    // 0x35F
    memset(data,0,8); data[0]='L'; data[1]='I'; data[4]=0x01;
    sendFrame(vbus, 0x35F, data, 8);
    Logger::debug("CAN TX: packV=%.2fV SoC=%d%%", packV, (int)socPer);
}
