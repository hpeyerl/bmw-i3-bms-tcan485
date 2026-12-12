#pragma once
// =============================================================================
// CANManager.h  - BMW i3 CSC BMS on LilyGo T-CAN485
//
// TX (SimpBMS protocol): frames 0x351/355/356/35A/35E/35F every 1 s
// RX (FreeRTOS task on Core 0):
//   - Charger/inverter heartbeat detection -> balance inhibit
//   BMW i3 variant (polled; confirmed vs the real SME):
//     - Command TX           0x080-0x087 (C7 10 00 ..) every 24 ms
//     - Cell frames          0x12N-0x15N (LE 16-bit mV); temps 0x17N; status 0x10N/1CN/1DN
//   Mini-E variant (polled):
//     - Cell voltage frames  0x0A0-0x15F (lower nibble=mod, upper nibble=type)
//     - Temperature frames   0x170-0x17F
//     - Command TX           0x080|nextmes (sent every loop iteration)
//
// Hardware: SN65HVD231 CAN transceiver on T-CAN485 board
//   PIN_CAN_TX / PIN_CAN_RX defined in pin_config.h
// =============================================================================
#include <Arduino.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "bms_config.h"
#include "can/ICanBackend.h"
#include "can/TwaiBackend.h"
#if MAX_CAN_BUSES > 1
#include "can/Mcp2515Backend.h"
#include "can/Mcp2518fdBackend.h"
#endif
#include "SdoServer.h"

// BMW i3 staging data - populated by CAN RX task, read by BMSModuleManager
#define I3_MAX_MODS     9   // index 0 unused; 1..8 = module address
struct I3SlaveData {
    float    cellV[12];     // cell voltages in volts (0.0 = not yet received)
    float    temp[2];       // temperatures in degC
    bool     fresh;         // true = new data since last read by BMSModuleManager
    uint32_t lastSeenMs;    // millis() timestamp of last received frame
    uint8_t  dmcBytes[8];   // raw DMC bytes from 0x4A0 reply (enumeration)
};

class CANManager {
public:
    CANManager();
    bool begin();
    void end();
    bool isRunning() const;

    // TX - SimpBMS summary frames
    void sendBatterySummary();

    // TX - BMW i3 CSC enumeration commands (called from SerialConsole / main).
    // bus defaults to 0 (the only CSC bus on a single-bus board); console
    // callers stay unchanged until a bus selector is added.
    void sendI3WakeFrame(int bus = 0);
    void sendI3FindUnassigned(int bus = 0);
    void sendI3AssignID(uint8_t newID, const uint8_t dmcBytes[8], int bus = 0);
    void sendI3ResetAllIDs(uint8_t maxID = 14, int bus = 0);
    void sendI3BalanceReset(int bus = 0);

    // TX - Mini-E periodic command (CSC_VARIANT_MINIE, called from main loop per bus)
    void sendMiniECommand(int bus);

    // TX - BMWI3 periodic command (CSC_VARIANT_BMWI3, called from main loop per bus)
    // Sends confirmed SME format: C7 10 00 50 20 00 [counter] [CRC] on 0x080-0x087
    void sendBMWI3Command(int bus);

    // TX - generic frame on a specific bus
    void sendFrame(int bus, uint32_t id, const uint8_t *data, uint8_t len, bool extended = false);

    // RX dispatch (called internally by RX task). `bus` = index of the bus the
    // frame arrived on, stamped onto the (bus, addr) module identity.
    void processRxFrame(int bus, const CanFrame &msg);

    // Charger/inverter heartbeat
    bool  getChargerActive() const;
    float getCanCurrentA()   const;
    bool  hasExternalDevice() const;   // true once a non-CSC frame received
    uint32_t getI3LastSeen(int bus, int addr) const;  // lastSeenMs for (bus, module addr)
    uint32_t getMsSinceLastRx() const;       // ms since most recent RX frame (0 = none yet / just arrived)

    // BMW i3 / Mini-E slave data (called by BMSModuleManager each BMS cycle)
    bool getI3SlaveData(int bus, int addr, I3SlaveData &out);

    // Unassigned CSC detection (set by RX task when 0x4A0 seen without known ID)
    bool  hasUnassignedCSC() const;
    void  clearUnassignedFlag();
    const uint8_t* getUnassignedDMC() const;

private:
    bool         running;

    // CAN transport: one backend per active bus, indexed by bus. Classic ESP32
    // has a single TWAI controller, so at most one bus uses twaiBackend; others
    // would be SPI backends (Phase 4b). backends[b] == nullptr if bus b is absent.
    // One RX task per bus; rxCtx carries each task's (this, bus).
    TwaiBackend  twaiBackend;
#if MAX_CAN_BUSES > 1
    Mcp2515Backend   mcpBackend[MAX_CAN_BUSES];     // CAN_MCP2515 buses
    Mcp2518fdBackend mcp2518Backend[MAX_CAN_BUSES]; // CAN_MCP2518FD buses
#endif
    ICanBackend *backends[MAX_CAN_BUSES];
    TaskHandle_t rxTaskHandles[MAX_CAN_BUSES];
    struct RxCtx { CANManager *self; int bus; };
    RxCtx        rxCtx[MAX_CAN_BUSES];

    uint32_t     lastChargerSeen;
    float        canCurrentA;
    bool         externalDeviceSeen;
    volatile uint32_t lastRxMs;   // millis() of last received frame; updated by RX task

    // Per-bus staging, indexed [bus][addr]. addr is 1..8 within each bus.
    I3SlaveData  i3data[MAX_CAN_BUSES][I3_MAX_MODS];

    // Accumulator for multi-sub-frame i3 cell sets
    struct I3CellAcc {
        float   cells[12];
        uint8_t framesRx;   // bitmask: bits 0/1/2 = sub-frames 0/1/2 received
    } i3acc[MAX_CAN_BUSES][I3_MAX_MODS];

    // Mini-E command sequencer state (per bus)
    uint8_t  miniE_nextmes[MAX_CAN_BUSES];   // 0x00..0x0B, wraps at 0x0C
    uint8_t  miniE_mescycle[MAX_CAN_BUSES];  // 0x00..0x0F, wraps at 0x10
    uint8_t  miniE_testcycle[MAX_CAN_BUSES]; // 0..3, ramps up to enable measurements

    // Mini-E CRC8 helper
    uint8_t  miniEChecksum(uint32_t msgId, const uint8_t *buf, uint8_t len, uint8_t idx);

    // BMWI3 command counter (per bus, independent of miniE_mescycle)
    uint16_t bmwI3_counter[MAX_CAN_BUSES]; // cycle count: 0-3=init, 4+=steady state

    // Unassigned CSC enumeration state
    bool    unassignedSeen;
    uint8_t unassignedDMC[8];

    // CANopen SDO server (node 5) for the evj55 dashboard
    SdoServer sdoServer;

    static void rxTaskFn(void *param);
};
