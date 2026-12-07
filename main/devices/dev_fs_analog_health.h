#ifndef DEV_FS_ANALOG_HEALTH_H_
#define DEV_FS_ANALOG_HEALTH_H_

// DevFsAnalogHealth - FsAnalog health monitoring device
//
// Per FW2026 plan Section 3.5:
// - Rail voltage monitoring via ADC (24V, 12V, 12V-digital)
// - PT ADC status (CRC errors, samples, overruns)
// - TC ADC status (open mask)
// - Temperature readings (CJC, ESP internal)
// - Link statistics for POWER and CAPFILL ports
// - Sends FsAnalogHealthPacket at 1 Hz + on fault edges (≤10 Hz)

#include <Arduino.h>

#include "avionics.h"
#include "fs_board_config.h"
#include "packets.h"

namespace avionics {

class DevFsAnalogHealth : public Device {
   public:
    DevFsAnalogHealth() : Device() {}

    void Setup() override {
        Serial.println("DevFsAnalogHealth: Initializing...");

        // Initialize rail PGOOD pins as ADC inputs
        pinMode(k24vPgoodPin, INPUT);
        pinMode(k12vPgoodPin, INPUT);
        pinMode(k12vDigitalPgoodPin, INPUT);

        // Store reset reason
        reset_reason_ = esp_reset_reason();

        Serial.println("DevFsAnalogHealth: Initialization complete");
    }

    void Loop() override {
        uint32_t now = millis();

        // Run at 1 Hz normally, up to 10 Hz on fault edges
        if (now - last_send_ms_ < send_interval_ms_) {
            return;
        }

        // Build packet
        FsAnalogHealthPacket pkt = {};
        pkt.ts = esp_timer_get_time();

        // Set provisional flag
#ifdef FS_PROVISIONAL_MAP
        pkt.flags = 0x01;
#else
        pkt.flags = 0x00;
#endif

        // Read rail voltages
        ReadRailVoltages(pkt);

        // PT ADC status - populated from cached stats
        pkt.pt_present_mask = pt_present_mask_;
        pkt.ads131_status[0] = 0;
        pkt.ads131_status[1] = 0;
        pkt.ads131_spi_crc_err[0] = pt_spi_crc_err_[0];
        pkt.ads131_spi_crc_err[1] = pt_spi_crc_err_[1];
        pkt.pt_samples_total = pt_samples_total_;
        pkt.pt_drdy_overrun = pt_drdy_overrun_;
        pkt.pt_raw_tx_drop = 0;

        // TC ADC status
        pkt.ads124_status = 0;
        pkt.tc_open_mask = tc_open_mask_;

        // Temperatures
        pkt.cjc_c10 = cjc_c10_;
        pkt.ads124_temp_c10 = 0;

        // ESP32 internal temperature sensor
#if CONFIG_IDF_TARGET_ESP32S3
        float esp_temp = temperatureRead();
        pkt.esp_temp_c10 = (int16_t)(esp_temp * 10.0f);
#else
        pkt.esp_temp_c10 = 0;
#endif

        // System stats
        pkt.reset_reason = reset_reason_;
        pkt.uptime_ms = now;
        pkt.min_free_heap = esp_get_minimum_free_heap_size();

        // Link stats (populated by comms layer)
        pkt.link_power = {};
        pkt.link_capfill = {};

        // Padding for unique packet size
        pkt.padding = 0xAA;

        // Check for fault edges
        bool fault_edge = DetectFaultEdge(pkt);

        // Send packet to FsPower for relay to Pi
        Send(DeviceType::DevFsPiPacketBroadcaster, pkt);

        last_send_ms_ = now;

        // Increase rate on fault edges (up to 10 Hz)
        if (fault_edge) {
            send_interval_ms_ = 100;
            fault_edge_count_++;
            if (fault_edge_count_ > 10) {
                send_interval_ms_ = 1000;
                fault_edge_count_ = 0;
            }
        } else {
            send_interval_ms_ = 1000;
            fault_edge_count_ = 0;
        }
    }

    // Called by DevFsPressureTransducers to update PT stats
    void UpdatePtStats(uint16_t present_mask, uint16_t crc_err_0, uint16_t crc_err_1,
                       uint32_t samples_total, uint16_t drdy_overrun) {
        pt_present_mask_ = present_mask;
        pt_spi_crc_err_[0] = crc_err_0;
        pt_spi_crc_err_[1] = crc_err_1;
        pt_samples_total_ = samples_total;
        pt_drdy_overrun_ = drdy_overrun;
    }

    // Called by DevFsThermocouples to update TC stats
    void UpdateTcStats(uint8_t open_mask, int16_t cjc_c10) {
        tc_open_mask_ = open_mask;
        cjc_c10_ = cjc_c10;
    }

   private:
    uint32_t last_send_ms_ = 0;
    uint32_t send_interval_ms_ = 1000;
    uint8_t reset_reason_ = 0;
    uint8_t fault_edge_count_ = 0;

    // Previous state for edge detection
    uint8_t prev_rail_good_ = 0xFF;

    // Rail fault edge counters (saturating)
    uint8_t rail_falls_[3] = {0, 0, 0};

    // PT stats (updated by transducers device)
    uint16_t pt_present_mask_ = 0;
    uint16_t pt_spi_crc_err_[2] = {0, 0};
    uint32_t pt_samples_total_ = 0;
    uint16_t pt_drdy_overrun_ = 0;

    // TC stats (updated by thermocouples device)
    uint8_t tc_open_mask_ = 0;
    int16_t cjc_c10_ = 250;  // Default 25.0C

    void ReadRailVoltages(FsAnalogHealthPacket& pkt) {
        // Read raw ADC values (12-bit, 3.3V reference)
        int raw_24v = analogRead(k24vPgoodPin);
        int raw_12v = analogRead(k12vPgoodPin);
        int raw_12vd = analogRead(k12vDigitalPgoodPin);

        // Convert to mV
        pkt.rail_pin_mv[0] = (uint16_t)((raw_24v * 3300) / 4095);
        pkt.rail_pin_mv[1] = (uint16_t)((raw_12v * 3300) / 4095);
        pkt.rail_pin_mv[2] = (uint16_t)((raw_12vd * 3300) / 4095);

        // Estimate bus voltage based on divider (if present)
        // These may be digital PGOOD signals (high/low) or divided analog
        // For now, treat as digital PGOOD: >1.5V = good
        pkt.rail_good = 0;
        for (int i = 0; i < 3; i++) {
            if (pkt.rail_pin_mv[i] > 1500) {
                pkt.rail_good |= (1 << i);
            }
            // Estimate voltage assumes 10:1 divider (placeholder)
            pkt.rail_est_mv[i] = pkt.rail_pin_mv[i] * 10;
        }

        // Count falling edges
        if (prev_rail_good_ != 0xFF) {
            for (int i = 0; i < 3; i++) {
                bool was_good = (prev_rail_good_ & (1 << i)) != 0;
                bool is_good = (pkt.rail_good & (1 << i)) != 0;
                if (was_good && !is_good) {
                    if (rail_falls_[i] < 255) rail_falls_[i]++;
                }
            }
        }
        prev_rail_good_ = pkt.rail_good;

        pkt.rail_falls[0] = rail_falls_[0];
        pkt.rail_falls[1] = rail_falls_[1];
        pkt.rail_falls[2] = rail_falls_[2];
    }

    bool DetectFaultEdge(const FsAnalogHealthPacket& pkt) {
        bool edge = false;

        // Rail fault edge
        if (prev_rail_good_ != 0xFF) {
            if ((prev_rail_good_ & 0x07) != (pkt.rail_good & 0x07)) {
                edge = true;
            }
        }

        return edge;
    }
};

REGISTER_AVIONICS_DEVICE(DevFsAnalogHealth);

}  // namespace avionics

#endif  // DEV_FS_ANALOG_HEALTH_H_
