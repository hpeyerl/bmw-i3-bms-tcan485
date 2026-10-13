// =============================================================================
// Mcp2515Backend.cpp - MCP2515-over-SPI implementation of ICanBackend.
// Built only when MAX_CAN_BUSES > 1 (boards with an SPI CAN channel).
// =============================================================================
#include "Mcp2515Backend.h"
#if MAX_CAN_BUSES > 1

#include <SPI.h>
#include <mcp_can.h>
#include "../Logger.h"

static uint8_t speedConst(uint32_t baud)
{
    switch (baud) {
        case 1000000: return CAN_1000KBPS;
        case 500000:  return CAN_500KBPS;
        case 250000:  return CAN_250KBPS;
        case 125000:  return CAN_125KBPS;
        default:      return CAN_500KBPS;
    }
}

static uint8_t oscConst(uint32_t hz)
{
    switch (hz) {
        case 20000000: return MCP_20MHZ;
        case 16000000: return MCP_16MHZ;
        case 8000000:  return MCP_8MHZ;
        default:       return MCP_16MHZ;
    }
}

Mcp2515Backend::Mcp2515Backend() : running_(false), mcp_(nullptr)
{
    cfg_ = {};
}

Mcp2515Backend::~Mcp2515Backend()
{
    if (mcp_) delete mcp_;
}

bool Mcp2515Backend::begin(const CanBackendConfig &cfg)
{
    cfg_ = cfg;
    // Remap the SPI bus to the board's MCP2515 pins, then hand CS to the library
    // (which drives the global SPI instance).
    SPI.begin(cfg.sckPin, cfg.misoPin, cfg.mosiPin, cfg.csPin);
    if (!mcp_) mcp_ = new MCP_CAN(cfg.csPin);

    if (mcp_->begin(MCP_ANY, speedConst(cfg.baud), oscConst(cfg.oscFreq)) != CAN_OK) {
        Logger::error("CAN(MCP2515): begin failed (CS=GPIO%d osc=%luHz)",
                      cfg.csPin, (unsigned long)cfg.oscFreq);
        return false;
    }
    mcp_->setMode(MCP_NORMAL);
    if (cfg.intPin >= 0) pinMode(cfg.intPin, INPUT_PULLUP);
    running_ = true;
    return true;
}

void Mcp2515Backend::end()
{
    running_ = false;
}

bool Mcp2515Backend::receive(CanFrame &out, uint32_t timeoutMs)
{
    if (!running_ || !mcp_) return false;
    uint32_t start = millis();
    for (;;) {
        // INT low = RX buffer non-empty; fall back to polling checkReceive() if
        // this bus has no INT pin wired.
        bool avail = (cfg_.intPin >= 0) ? (digitalRead(cfg_.intPin) == LOW)
                                        : (mcp_->checkReceive() == CAN_MSGAVAIL);
        if (avail) {
            unsigned long rxId = 0;
            uint8_t ext = 0, len = 0, buf[8] = {0};
            if (mcp_->readMsgBuf(&rxId, &ext, &len, buf) == CAN_OK) {
                out.id       = (uint32_t)rxId;
                out.extended = ext ? true : false;
                out.len      = (len <= 8) ? len : 8;
                memset(out.data, 0, sizeof(out.data));
                memcpy(out.data, buf, out.len);
                return true;
            }
        }
        if (millis() - start >= timeoutMs) return false;
        delay(1);
    }
}

bool Mcp2515Backend::transmit(const CanFrame &f)
{
    if (!running_ || !mcp_) return false;
    uint8_t res = mcp_->sendMsgBuf(f.id, f.extended ? 1 : 0, f.len, (uint8_t *)f.data);
    if (res != CAN_OK)
        Logger::debug("CAN(MCP2515) TX err %d on ID 0x%03X", res, f.id);
    return true;
}

CanPollResult Mcp2515Backend::poll()
{
    // No automatic bus-off recovery for the MCP2515 path yet (the TWAI bus-off
    // dance is controller-specific). A future revision can re-init on error here.
    return CanPollResult::Idle;
}

#endif // MAX_CAN_BUSES > 1
