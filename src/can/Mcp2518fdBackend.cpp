// =============================================================================
// Mcp2518fdBackend.cpp - MCP2518FD (classic CAN 2.0 mode) via ACAN2517FD.
// Built only when MAX_CAN_BUSES > 1.
// =============================================================================
#include "Mcp2518fdBackend.h"
#if MAX_CAN_BUSES > 1

#include <SPI.h>
#include <ACAN2517FD.h>
#include "../Logger.h"

// Single MCP2518FD bus -> one global instance for the C-style ISR trampoline
// that ACAN2517FD::begin() requires (plain void(*)(void)).
static ACAN2517FD *g_mcp2518 = nullptr;
static void IRAM_ATTR mcp2518_isr() { if (g_mcp2518) g_mcp2518->isr(); }

static ACAN2517FDSettings::Oscillator oscFor(uint32_t hz)
{
    switch (hz) {
        case 20000000: return ACAN2517FDSettings::OSC_20MHz;
        case  4000000: return ACAN2517FDSettings::OSC_4MHz10xPLL;
        default:       return ACAN2517FDSettings::OSC_40MHz;   // common T-2CAN-FD crystal
    }
}

Mcp2518fdBackend::Mcp2518fdBackend() : running_(false), mcp_(nullptr) { cfg_ = {}; }
Mcp2518fdBackend::~Mcp2518fdBackend() { if (mcp_) delete mcp_; }

bool Mcp2518fdBackend::begin(const CanBackendConfig &cfg)
{
    cfg_ = cfg;
    SPI.begin(cfg.sckPin, cfg.misoPin, cfg.mosiPin, cfg.csPin);
    if (!mcp_) mcp_ = new ACAN2517FD(cfg.csPin, SPI, cfg.intPin);
    g_mcp2518 = mcp_;

    ACAN2517FDSettings settings(oscFor(cfg.oscFreq), cfg.baud, DataBitRateFactor::x1);
    settings.mRequestedMode = ACAN2517FDSettings::Normal20B;   // classic CAN 2.0, no FD

    uint32_t err = mcp_->begin(settings, mcp2518_isr);
    if (err) {
        Logger::error("CAN(MCP2518FD): begin err 0x%08X (CS=GPIO%d osc=%luHz)",
                      err, cfg.csPin, (unsigned long)cfg.oscFreq);
        return false;
    }
    running_ = true;
    return true;
}

void Mcp2518fdBackend::end() { running_ = false; }

bool Mcp2518fdBackend::receive(CanFrame &out, uint32_t timeoutMs)
{
    if (!running_ || !mcp_) return false;
    uint32_t start = millis();
    for (;;) {
        if (mcp_->available()) {
            CANFDMessage m;
            if (mcp_->receive(m)) {
                out.id       = m.id;
                out.extended = m.ext;
                out.len      = (m.len <= 8) ? m.len : 8;
                memset(out.data, 0, sizeof(out.data));
                memcpy(out.data, m.data, out.len);
                return true;
            }
        }
        if (millis() - start >= timeoutMs) return false;
        delay(1);
    }
}

bool Mcp2518fdBackend::transmit(const CanFrame &f)
{
    if (!running_ || !mcp_) return false;
    CANFDMessage m;
    m.id   = f.id;
    m.ext  = f.extended;
    m.type = CANFDMessage::CAN_DATA;   // classic data frame
    m.len  = (f.len <= 8) ? f.len : 8;
    memcpy(m.data, f.data, m.len);
    mcp_->tryToSend(m);                // queue-full is still "attempted"
    return true;
}

CanPollResult Mcp2518fdBackend::poll() { return CanPollResult::Idle; }

#endif // MAX_CAN_BUSES > 1
