#pragma once
// =============================================================================
// board_config.h - compile-time CAN bus topology per board.
//
// CAN transport + GPIOs + bit rate are a property of the BOARD wiring, not a
// user setting, so they live here (version-controlled) and are selected by the
// platformio build flag (-DBOARD_*). Only the per-bus CSC protocol (variant)
// and the vehicle-bus selector are runtime/NVS config - see EEPROMSettings
// busVariant[]/vehicleBus.
//
// To add a board: add a `-DBOARD_<name>` build flag in platformio.ini and a
// matching kBuses[] block below. Document its pins/osc freq in the README.
// =============================================================================
#include <stdint.h>
#include "bms_config.h"    // DEFAULT_CSC_VARIANT, MAX_CAN_BUSES
#include "pin_config.h"    // PIN_CAN_TX/RX, CAN_BAUD_RATE

enum CanTransport {
    CAN_TWAI    = 0,   // ESP32 native TWAI controller (one per classic ESP32)
    CAN_MCP2515 = 1    // MCP2515 over SPI (added in Phase 4b)
};

// One physical CAN bus. TWAI uses tx/rxPin; MCP2515 uses cs/intPin + oscFreq
// (the unused fields are set to -1 / 0).
struct CanBusDef {
    CanTransport transport;
    int          txPin;          // TWAI
    int          rxPin;          // TWAI
    int          csPin;          // MCP2515 chip select
    int          intPin;         // MCP2515 interrupt
    int          sckPin;         // MCP2515 SPI clock
    int          misoPin;        // MCP2515 SPI MISO
    int          mosiPin;        // MCP2515 SPI MOSI
    uint32_t     oscFreq;        // MCP2515 crystal, Hz
    uint32_t     baud;           // bit rate
    uint8_t      defaultVariant; // seeds NVS busVariant[] on factory reset
};

// ---------------------------------------------------------------------------
// Per-board bus tables
// ---------------------------------------------------------------------------
#if defined(BOARD_TCAN485)
// LilyGo T-CAN485: single native TWAI bus.
static const CanBusDef kBuses[] = {
    { CAN_TWAI, PIN_CAN_TX, PIN_CAN_RX, -1, -1, -1, -1, -1, 0, CAN_BAUD_RATE, DEFAULT_CSC_VARIANT },
};
static const uint8_t kDefaultVehicleBus = 0;

#elif defined(BOARD_T2CAN)
// LilyGo T-2CAN: native TWAI (bus 0, vehicle) + MCP2515-over-SPI (bus 1, private CSC).
// Pin map per hardware: TWAI TX=IO6 RX=IO7; MCP2515 CS=IO10 INT=IO8 SCK=IO12 MISO=IO13
// MOSI=IO11, 16 MHz crystal. defaultVariant seeds NVS - set for the BMWI3BUS packs;
// change per bus at runtime with CANx_VARIANT=n.
static const CanBusDef kBuses[] = {
    { CAN_TWAI,    6, 7, -1, -1, -1, -1, -1,        0, CAN_BAUD_RATE, CSC_VARIANT_BMWI3BUS },
    { CAN_MCP2515, -1, -1, 10, 8, 12, 13, 11, 16000000UL, CAN_BAUD_RATE, CSC_VARIANT_BMWI3BUS },
};
static const uint8_t kDefaultVehicleBus = 0;

#else
# error "No board CAN config selected. Define a -DBOARD_* flag (see board_config.h)."
#endif

static const int kNumBuses = (int)(sizeof(kBuses) / sizeof(kBuses[0]));

// The compile-time bus table must fit the static staging arrays.
static_assert(sizeof(kBuses) / sizeof(kBuses[0]) <= MAX_CAN_BUSES,
              "kNumBuses exceeds MAX_CAN_BUSES - raise MAX_CAN_BUSES in bms_config.h");
