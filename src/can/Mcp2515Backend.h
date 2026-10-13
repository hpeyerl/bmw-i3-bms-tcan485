#pragma once
// =============================================================================
// Mcp2515Backend.h - ICanBackend over an MCP2515 CAN controller on SPI.
//
// Used for the 2nd+ CAN bus on boards whose extra channels are MCP2515 (e.g.
// LilyGo T-2CAN bus 1). Wraps the coryjfowler/mcp_can library (lowest-friction,
// widely deployed on ESP32). Compiled only when MAX_CAN_BUSES > 1, so single-bus
// boards neither build this nor pull the library dependency.
//
// NOTE: written against the pin map + library but NOT yet verified on hardware.
// =============================================================================
#include "../bms_config.h"   // MAX_CAN_BUSES
#if MAX_CAN_BUSES > 1

#include <Arduino.h>
#include "ICanBackend.h"

class MCP_CAN;   // fwd-decl: keep the mcp_can header out of this interface header

class Mcp2515Backend : public ICanBackend {
public:
    Mcp2515Backend();
    ~Mcp2515Backend() override;

    bool          begin(const CanBackendConfig &cfg) override;
    void          end() override;
    bool          isRunning() const override { return running_; }
    bool          receive(CanFrame &out, uint32_t timeoutMs) override;
    bool          transmit(const CanFrame &f) override;
    CanPollResult poll() override;

private:
    CanBackendConfig cfg_;
    bool             running_;
    MCP_CAN         *mcp_;
};

#endif // MAX_CAN_BUSES > 1
