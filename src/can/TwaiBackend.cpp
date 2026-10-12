// =============================================================================
// TwaiBackend.cpp - native TWAI implementation of ICanBackend.
// =============================================================================
#include "TwaiBackend.h"
#include "../Logger.h"

// Map a bit rate to a TWAI timing config. Only 500k is used by the BMW i3 BMS;
// the others are provided so a per-bus baud in the config table just works.
static twai_timing_config_t timingFor(uint32_t baud)
{
    switch (baud) {
        case 1000000: { twai_timing_config_t t = TWAI_TIMING_CONFIG_1MBITS();   return t; }
        case 500000:  { twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS(); return t; }
        case 250000:  { twai_timing_config_t t = TWAI_TIMING_CONFIG_250KBITS(); return t; }
        case 125000:  { twai_timing_config_t t = TWAI_TIMING_CONFIG_125KBITS(); return t; }
        default:      { twai_timing_config_t t = TWAI_TIMING_CONFIG_500KBITS(); return t; }
    }
}

bool TwaiBackend::installAndStart()
{
    twai_general_config_t g = TWAI_GENERAL_CONFIG_DEFAULT(
        (gpio_num_t)cfg_.txPin,
        (gpio_num_t)cfg_.rxPin,
        TWAI_MODE_NORMAL
    );
    g.tx_queue_len = 8;    // one full BMWI3BUS burst
    g.rx_queue_len = 32;   // headroom for 8 CSCs broadcasting
    twai_timing_config_t t = timingFor(cfg_.baud);
    twai_filter_config_t f = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    if (twai_driver_install(&g, &t, &f) != ESP_OK) {
        Logger::error("CAN: twai_driver_install failed (GPIO%d/GPIO%d)",
                      cfg_.txPin, cfg_.rxPin);
        return false;
    }
    if (twai_start() != ESP_OK) {
        Logger::error("CAN: twai_start failed");
        twai_driver_uninstall();
        return false;
    }
    // ESP32 chip V3 TWAI IER workaround - uncomment if CAN RX is silent:
    // *((volatile uint32_t *)0x3FF6B014) = 0xEF;
    return true;
}

bool TwaiBackend::begin(const CanBackendConfig &cfg)
{
    cfg_     = cfg;
    running_ = installAndStart();
    return running_;
}

void TwaiBackend::end()
{
    if (!running_) return;
    twai_stop();
    twai_driver_uninstall();
    running_ = false;
}

bool TwaiBackend::receive(CanFrame &out, uint32_t timeoutMs)
{
    twai_message_t m;
    if (twai_receive(&m, pdMS_TO_TICKS(timeoutMs)) != ESP_OK) return false;
    out.id       = m.identifier;
    out.extended = m.extd;
    out.len      = (m.data_length_code <= 8) ? m.data_length_code : 8;
    memset(out.data, 0, sizeof(out.data));
    memcpy(out.data, m.data, out.len);
    return true;
}

bool TwaiBackend::transmit(const CanFrame &f)
{
    // Check controller state before TX. Calling twai_transmit() during bus-off
    // with pending frames in the queue causes tx_msg_count to go negative,
    // triggering an assert crash in the ESP-IDF TWAI driver.
    twai_status_info_t status;
    if (twai_get_status_info(&status) != ESP_OK ||
        status.state != TWAI_STATE_RUNNING)
        return false;

    twai_message_t m;
    memset(&m, 0, sizeof(m));
    m.identifier       = f.id;
    m.extd             = f.extended ? 1 : 0;
    m.data_length_code = (f.len <= 8) ? f.len : 8;
    memcpy(m.data, f.data, m.data_length_code);
    // Non-blocking: drop frame if TX queue full rather than blocking the caller.
    esp_err_t res = twai_transmit(&m, 0);
    if (res != ESP_OK)
        Logger::debug("CAN TX err 0x%02X on ID 0x%03X", res, f.id);
    return true;
}

CanPollResult TwaiBackend::poll()
{
    // Called on receive timeout: check for bus-off and recover. sendFrame()
    // checks state before TX so no frames are queued during bus-off - safe to
    // uninstall and reinstall the driver here.
    twai_status_info_t status;
    if (twai_get_status_info(&status) == ESP_OK &&
        status.state == TWAI_STATE_BUS_OFF) {
        Logger::warn("CAN: bus-off detected, recovering...");
        twai_stop();
        twai_driver_uninstall();
        vTaskDelay(pdMS_TO_TICKS(200));
        if (installAndStart()) {
            Logger::warn("CAN: recovered from bus-off");
            return CanPollResult::Recovered;
        }
        Logger::error("CAN: recovery failed");
        running_ = false;
        return CanPollResult::Dead;
    }
    return CanPollResult::Idle;
}
