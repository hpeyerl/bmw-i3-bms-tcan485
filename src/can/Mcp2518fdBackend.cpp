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

CanPollResult Mcp2518fdBackend::poll()
{
    if (!running_ || !mcp_) return CanPollResult::Idle;

    // Bus-off detection + recovery. Called by CANManager on an RX-timeout (i.e.
    // when the bus has gone quiet). The MCP2518FD walks to bus-off when its TX
    // frames go un-ACKed - e.g. the CSC poll firing into a bus whose CSCs have
    // slept, or a cable fault. Previously this backend did nothing here, so the
    // SPI bus could sit dead and SILENT (no log, no recovery) until a reboot.
    //
    // CiTREC (errorCounters): bit 20 = TXBO (transmitter in bus-off), bits 15:8 =
    // TEC. On bus-off, cycle through Configuration mode: that aborts TX, resets the
    // CAN protocol/error state, and re-enters the bus on return to Normal20B -
    // lightweight vs a full re-begin (which would re-create the ISR task).
    const uint32_t trec = mcp_->errorCounters();
    if (trec & (1UL << 20)) {                       // TXBO set -> bus-off
        const unsigned tec = (unsigned)((trec >> 8) & 0xFF);
        Logger::warn("CAN(MCP2518FD): bus-off (TEC=%u), recovering...", tec);
        mcp_->setOperationMode(ACAN2517FDSettings::Configuration);
        mcp_->setOperationMode(ACAN2517FDSettings::Normal20B);
        Logger::warn("CAN(MCP2518FD): recovered from bus-off");
        return CanPollResult::Recovered;
    }
    return CanPollResult::Idle;
}

#endif // MAX_CAN_BUSES > 1
