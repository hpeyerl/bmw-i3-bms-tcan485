#pragma once
// =============================================================================
// TwaiBackend.h - ICanBackend over the ESP32 native TWAI (CAN) peripheral.
//
// This is the lift of the original CANManager TWAI code (install/start, receive,
// transmit, bus-off recovery) into the backend abstraction. Behaviour is
// intended to be identical to the pre-refactor single-bus firmware.
//
// Classic ESP32 has exactly ONE TWAI controller, so at most one instance of this
// backend can be active. Additional buses use an SPI backend (Phase 4).
// =============================================================================
#include <Arduino.h>
#include <driver/twai.h>
#include "ICanBackend.h"

class TwaiBackend : public ICanBackend {
public:
    TwaiBackend() : running_(false) { cfg_ = {0, 0, 0}; }

    bool          begin(const CanBackendConfig &cfg) override;
    void          end() override;
    bool          isRunning() const override { return running_; }
    bool          receive(CanFrame &out, uint32_t timeoutMs) override;
    bool          transmit(const CanFrame &f) override;
    CanPollResult poll() override;

private:
    bool installAndStart();   // shared by begin() and bus-off recovery in poll()

    CanBackendConfig cfg_;
    bool             running_;
};
