#pragma once
// =============================================================================
// ICanBackend.h - transport-agnostic CAN backend interface
//
// Phase 1 of the multi-bus port (docs/MULTIBUS_PORT_PLAN.md). CANManager owns a
// backend instead of calling the TWAI driver directly, so the same protocol
// decode/TX logic can later sit on top of native TWAI, esp_twai (ESP32-P4), or
// an MCP2515 over SPI - selected per bus, with NO board #ifdefs in the BMS logic.
//
// A backend knows ONLY how to move frames on one physical bus. It carries no
// BMW i3 / Mini-E protocol knowledge - that all stays in CANManager.
// =============================================================================
#include <stdint.h>
#include <string.h>

// Neutral CAN frame - replaces direct use of twai_message_t in the BMS code.
struct CanFrame {
    uint32_t id;         // 11- or 29-bit identifier
    uint8_t  len;        // 0..8
    uint8_t  data[8];
    bool     extended;   // true = 29-bit ID
};

// Per-bus transport configuration. Phase 1 carries only what native TWAI needs;
// Phase 3 folds this into the per-bus {transport, pins, baud, variant} table and
// Phase 4 adds SPI chip-select / interrupt fields for the MCP2515 backend.
struct CanBackendConfig {
    int      txPin;      // TWAI TX GPIO  (unused by SPI backends)
    int      rxPin;      // TWAI RX GPIO  (unused by SPI backends)
    uint32_t baud;       // bit rate, e.g. 500000
    // MCP2515-over-SPI backends only (unused by TWAI):
    int      csPin;      // chip select
    int      intPin;     // interrupt (-1 = poll only)
    int      sckPin;
    int      misoPin;
    int      mosiPin;
    uint32_t oscFreq;    // crystal, e.g. 16000000
};

// Result of a poll() call made when receive() times out. Lets the backend own
// transport-level recovery (e.g. TWAI bus-off) while CANManager owns the
// application-state reset that must follow a recovery.
enum class CanPollResult {
    Idle,        // nothing to do
    Recovered,   // bus was down and has been brought back up -> caller should
                 // reset its per-bus application state (stale timers, counters)
    Dead         // bus is down and could not be recovered
};

class ICanBackend {
public:
    virtual ~ICanBackend() {}

    // Install + start the controller. Returns false (and logs specifics) on failure.
    virtual bool begin(const CanBackendConfig &cfg) = 0;

    // Stop + uninstall the controller.
    virtual void end() = 0;

    virtual bool isRunning() const = 0;

    // Blocking receive, up to timeoutMs. Returns true and fills `out` on a frame.
    virtual bool receive(CanFrame &out, uint32_t timeoutMs) = 0;

    // Non-blocking transmit. Returns true if the controller was ready and the
    // frame was handed to the driver (queue-full is still "attempted" -> true);
    // returns false only if the controller was not in a transmittable state.
    virtual bool transmit(const CanFrame &f) = 0;

    // Called by the RX loop when receive() times out. Handles transport-level
    // recovery and reports whether a recovery just happened. See CanPollResult.
    virtual CanPollResult poll() = 0;
};
