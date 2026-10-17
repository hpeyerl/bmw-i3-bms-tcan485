#pragma once
// =============================================================================
// Mcp2518fdBackend.h - ICanBackend over an MCP2518FD (CAN-FD controller) on SPI,
// run in CLASSIC CAN 2.0 mode (the BMW CSCs are classic 500k). Used by the
// T-2CAN-FD, whose SPI controller is an MCP2518FD, not an MCP2515.
// Wraps pierremolinaro/ACAN2517FD. Compiled only when MAX_CAN_BUSES > 1.
// =============================================================================
#include "../bms_config.h"
#if MAX_CAN_BUSES > 1

#include <Arduino.h>
#include "ICanBackend.h"

class ACAN2517FD;   // fwd-decl: keep the ACAN2517FD header out of this interface

class Mcp2518fdBackend : public ICanBackend {
public:
    Mcp2518fdBackend();
    ~Mcp2518fdBackend() override;

    bool          begin(const CanBackendConfig &cfg) override;
    void          end() override;
    bool          isRunning() const override { return running_; }
    bool          receive(CanFrame &out, uint32_t timeoutMs) override;
    bool          transmit(const CanFrame &f) override;
    CanPollResult poll() override;

private:
    CanBackendConfig cfg_;
    bool             running_;
    ACAN2517FD      *mcp_;
};

#endif // MAX_CAN_BUSES > 1
