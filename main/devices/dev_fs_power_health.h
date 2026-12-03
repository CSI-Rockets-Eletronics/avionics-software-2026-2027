#ifndef DEV_FS_POWER_HEALTH_H_
#define DEV_FS_POWER_HEALTH_H_

// DevFsPowerHealth - FsPower health monitoring device
//
// Per FW2026 plan Section 3.5:
// - INA237 bus voltage, current, power, temperature via I2C
// - Continuity scan: 12 valve channels via CD74HC4067 mux
// - eReg IMON: 2 channels via same mux (I12, I13)
// - eReg PGOOD monitoring via GPIO
// - Valve enable readback
// - Sends FsPowerHealthPacket at 1 Hz + on fault edges (≤10 Hz)

#include <Arduino.h>
#include <Wire.h>

#include "avionics.h"
#include "fs_board_config.h"
#include "packets.h"

namespace avionics {

class DevFsPowerHealth : public Device {
   public:
    DevFsPowerHealth() : Device() {}

    void Setup() override {
        Serial.println("DevFsPowerHealth: Initializing...");

        // Initialize I2C for INA237
        wire_.begin(kIna237SdaPin, kIna237SclPin);
        wire_.setClock(400000);  // 400 kHz

        // Initialize INA237
        if (!InitIna237()) {
            Serial.println("DevFsPowerHealth: INA237 init failed");
        } else {
            Serial.println("DevFsPowerHealth: INA237 initialized");
        }

        // Initialize continuity mux select pins as outputs
        pinMode(kContMuxS0Pin, OUTPUT);
        pinMode(kContMuxS1Pin, OUTPUT);
        pinMode(kContMuxS2Pin, OUTPUT);
        pinMode(kContMuxS3Pin, OUTPUT);
        digitalWrite(kContMuxS0Pin, LOW);
        digitalWrite(kContMuxS1Pin, LOW);
        digitalWrite(kContMuxS2Pin, LOW);
        digitalWrite(kContMuxS3Pin, LOW);

        // Initialize continuity mux common as ADC input
        pinMode(kContMuxCommonPin, INPUT);

        // Initialize eReg PGOOD pins as inputs
        pinMode(kEregPgood1Pin, INPUT);
        pinMode(kEregPgood2Pin, INPUT);

        // Note: eReg power enable pins are managed by relay device
        // We only read their state here

        // Store reset reason
        reset_reason_ = esp_reset_reason();

        Serial.println("DevFsPowerHealth: Initialization complete");
    }

    void Loop() override {
        uint32_t now = millis();

        // Run at 1 Hz normally, up to 10 Hz on fault edges
        if (now - last_send_ms_ < send_interval_ms_) {
            return;
        }

        // Build packet
        FsPowerHealthPacket pkt = {};
        pkt.ts = esp_timer_get_time();

        // Set provisional flag
#ifdef FS_PROVISIONAL_MAP
        pkt.flags = 0x01;
#else
        pkt.flags = 0x00;
#endif

        // Read INA237
        ReadIna237(pkt);

        // Scan continuity mux (12 valve channels)
        ScanContinuity(pkt);

        // Read eReg IMON via mux (channels 12-13)
        ReadEregImon(pkt);

        // Read eReg PGOOD pins
        ReadEregPgood(pkt);

        // Read valve enable readback (actual GPIO states)
        ReadValveEnables(pkt);

        // System stats
        pkt.reset_reason = reset_reason_;
        pkt.uptime_ms = now;
        pkt.min_free_heap = esp_get_minimum_free_heap_size();

        // Link stats (populated by comms layer)
        // TODO: Wire up link stats from UartLink
        pkt.link_pi = {};
        pkt.link_analog = {};
        pkt.cmds_ok = cmds_ok_;
        pkt.cmds_rejected = cmds_rejected_;

        // Check for fault edges
        bool fault_edge = DetectFaultEdge(pkt);

        // Send packet to Pi via broadcaster
        Send(DeviceType::DevFsPiPacketBroadcaster, pkt);

        last_send_ms_ = now;

        // Increase rate on fault edges (up to 10 Hz)
        if (fault_edge) {
            send_interval_ms_ = 100;
            fault_edge_count_++;
            if (fault_edge_count_ > 10) {
                // Back to 1 Hz after 10 fast packets
                send_interval_ms_ = 1000;
                fault_edge_count_ = 0;
            }
        } else {
            send_interval_ms_ = 1000;
            fault_edge_count_ = 0;
        }
    }

    // Called by command handler to increment counters
    void IncrementCmdsOk() { cmds_ok_++; }
    void IncrementCmdsRejected() { cmds_rejected_++; }

   private:
    TwoWire wire_{0};
    uint32_t last_send_ms_ = 0;
    uint32_t send_interval_ms_ = 1000;
    uint8_t reset_reason_ = 0;
    uint8_t fault_edge_count_ = 0;

    // Command counters
    uint16_t cmds_ok_ = 0;
    uint16_t cmds_rejected_ = 0;

    // Previous state for edge detection
    uint8_t prev_ereg_pgood_ = 0xFF;
    uint16_t prev_valve_cont_ok_ = 0xFFFF;

    // INA237 register addresses (per INA237 datasheet Table 7-3)
    static constexpr uint8_t kIna237RegConfig = 0x00;
    static constexpr uint8_t kIna237RegAdcConfig = 0x01;
    static constexpr uint8_t kIna237RegShuntCal = 0x02;
    static constexpr uint8_t kIna237RegVshunt = 0x04;
    static constexpr uint8_t kIna237RegVbus = 0x05;
    static constexpr uint8_t kIna237RegDiagAlrt = 0x0B;
    static constexpr uint8_t kIna237RegCurrent = 0x07;
    static constexpr uint8_t kIna237RegPower = 0x08;
    static constexpr uint8_t kIna237RegDieTemp = 0x06;

    // INA237 constants
    // Current LSB = Max Expected Current / 2^15
    // For 20A max: Current_LSB = 20 / 32768 = 610.35 µA
    // SHUNT_CAL = 819.2e6 × Current_LSB × Rshunt
    //           = 819.2e6 × 610.35e-6 × 0.002 = 1000.2 ≈ 1000
    static constexpr float kCurrentLsb = 610.35e-6f;  // 610.35 µA per LSB
    static constexpr uint16_t kShuntCal = 1000;

    bool InitIna237() {
        // Check device ID
        wire_.beginTransmission(kIna237Address);
        wire_.write(0x3F);  // Manufacturer ID register
        if (wire_.endTransmission() != 0) {
            return false;
        }
        wire_.requestFrom(kIna237Address, (uint8_t)2);
        if (wire_.available() < 2) {
            return false;
        }
        uint16_t mfr_id = (wire_.read() << 8) | wire_.read();
        if (mfr_id != 0x5449) {  // "TI" in ASCII
            Serial.print("DevFsPowerHealth: INA237 wrong MFR ID: 0x");
            Serial.println(mfr_id, HEX);
            return false;
        }

        // Reset device
        WriteIna237Reg(kIna237RegConfig, 0x8000);
        delay(2);

        // Configure ADC: continuous mode, all channels, 1024 averages
        // ADC_CONFIG = 0x4E27 (continuous shunt+bus+temp, 1024 avg, 540µs conv)
        WriteIna237Reg(kIna237RegAdcConfig, 0x4E27);

        // Write shunt calibration
        WriteIna237Reg(kIna237RegShuntCal, kShuntCal);

        return true;
    }

    void WriteIna237Reg(uint8_t reg, uint16_t value) {
        wire_.beginTransmission(kIna237Address);
        wire_.write(reg);
        wire_.write((value >> 8) & 0xFF);
        wire_.write(value & 0xFF);
        wire_.endTransmission();
    }

    uint16_t ReadIna237Reg(uint8_t reg) {
        wire_.beginTransmission(kIna237Address);
        wire_.write(reg);
        wire_.endTransmission(false);
        wire_.requestFrom(kIna237Address, (uint8_t)2);
        if (wire_.available() < 2) {
            return 0;
        }
        uint16_t val = (wire_.read() << 8) | wire_.read();
        return val;
    }

    void ReadIna237(FsPowerHealthPacket& pkt) {
        // Bus voltage: 3.125 mV/LSB (per INA237 datasheet Section 7.6.5)
        uint16_t vbus_raw = ReadIna237Reg(kIna237RegVbus);
        pkt.vbus_mv = (uint32_t)vbus_raw * 3125 / 1000;

        // Current: signed, Current_LSB per LSB
        int16_t current_raw = (int16_t)ReadIna237Reg(kIna237RegCurrent);
        pkt.ibus_ma = (int32_t)(current_raw * kCurrentLsb * 1000.0f);

        // Power: 0.2 × Current_LSB × 2^15 = power LSB (W)
        // Power_LSB = 0.2 × 610.35e-6 × 32768 = 4W per LSB (20-bit value)
        uint32_t power_raw = (ReadIna237Reg(kIna237RegPower) << 8);
        // Read extended bits if needed
        pkt.power_mw = power_raw * 4;  // Approximate

        // Die temperature: 125 m°C/LSB, offset by 2^12
        int16_t temp_raw = (int16_t)ReadIna237Reg(kIna237RegDieTemp);
        pkt.die_temp_c10 = (temp_raw >> 4) * 125 / 100;  // Convert to 0.1°C

        // Diagnostic alert register
        pkt.diag_alrt = ReadIna237Reg(kIna237RegDiagAlrt);
    }

    void SetMuxChannel(int channel) {
        digitalWrite(kContMuxS0Pin, (channel & 0x01) ? HIGH : LOW);
        digitalWrite(kContMuxS1Pin, (channel & 0x02) ? HIGH : LOW);
        digitalWrite(kContMuxS2Pin, (channel & 0x04) ? HIGH : LOW);
        digitalWrite(kContMuxS3Pin, (channel & 0x08) ? HIGH : LOW);
    }

    void ScanContinuity(FsPowerHealthPacket& pkt) {
        pkt.valve_cont_ok = 0;

        // Scan all 12 valve continuity channels
        for (int mux_ch = 0; mux_ch < 12; mux_ch++) {
            // Find which valve this mux channel maps to
            int valve = kContMuxToValve[mux_ch];
            if (valve < 1 || valve > 12) continue;

            SetMuxChannel(mux_ch);
            delay(kContMuxSettleMs);  // 8 ms settling per board-map.md

            // Read ADC (12-bit, 3.3V reference)
            int raw = analogRead(kContMuxCommonPin);
            uint16_t mv = (uint16_t)((raw * 3300) / 4095);

            // Store in valve order (1-indexed, array 0-indexed)
            pkt.valve_cont_mv[valve - 1] = mv;

            // Continuity OK threshold: ~300-1200 mV expected for connected valve
            // Per board-map.md: 100k/10k divider, ~300mV nominal
            // Allow 100-2000 mV as valid range
            if (mv >= 100 && mv <= 2000) {
                pkt.valve_cont_ok |= (1 << (valve - 1));
            }
        }
    }

    void ReadEregImon(FsPowerHealthPacket& pkt) {
        // IMON1 is on mux channel 12
        SetMuxChannel(12);
        delay(kImonMuxSettleMs);  // 11 ms settling per board-map.md
        int raw1 = analogRead(kContMuxCommonPin);
        // IMON output: typical 1.5 mA/A, 2.2k load = 3.3 mV/A
        // ADC reading in mV, convert to mA (approximate)
        pkt.ereg_imon_ma[0] = (int16_t)((raw1 * 3300) / 4095);

        // IMON2 is on mux channel 13
        SetMuxChannel(13);
        delay(kImonMuxSettleMs);
        int raw2 = analogRead(kContMuxCommonPin);
        pkt.ereg_imon_ma[1] = (int16_t)((raw2 * 3300) / 4095);
    }

    void ReadEregPgood(FsPowerHealthPacket& pkt) {
        uint8_t pgood1 = digitalRead(kEregPgood1Pin) ? 1 : 0;
        uint8_t pgood2 = digitalRead(kEregPgood2Pin) ? 1 : 0;
        pkt.ereg_pgood = (pgood2 << 1) | pgood1;

        // Read enable pin states
        uint8_t en1 = digitalRead(kEregPwrEn1Pin) ? 1 : 0;
        uint8_t en2 = digitalRead(kEregPwrEn2Pin) ? 1 : 0;
        pkt.ereg_pwr_en = (en2 << 1) | en1;

        // Count falling edges (PGOOD going low = fault)
        if (prev_ereg_pgood_ != 0xFF) {
            if ((prev_ereg_pgood_ & 0x01) && !(pkt.ereg_pgood & 0x01)) {
                if (pkt.ereg_pgood_falls[0] < 255) pkt.ereg_pgood_falls[0]++;
            }
            if ((prev_ereg_pgood_ & 0x02) && !(pkt.ereg_pgood & 0x02)) {
                if (pkt.ereg_pgood_falls[1] < 255) pkt.ereg_pgood_falls[1]++;
            }
        }
        prev_ereg_pgood_ = pkt.ereg_pgood;
    }

    void ReadValveEnables(FsPowerHealthPacket& pkt) {
        pkt.valve_en_readback = 0;
        for (int i = 0; i < kNumValves; i++) {
            if (digitalRead(kAllValvePins[i])) {
                pkt.valve_en_readback |= (1 << i);
            }
        }
    }

    bool DetectFaultEdge(const FsPowerHealthPacket& pkt) {
        bool edge = false;

        // PGOOD falling edge
        if (prev_ereg_pgood_ != 0xFF) {
            if ((prev_ereg_pgood_ & 0x03) != (pkt.ereg_pgood & 0x03)) {
                edge = true;
            }
        }

        // Continuity loss
        if (prev_valve_cont_ok_ != 0xFFFF) {
            if ((prev_valve_cont_ok_ & pkt.valve_cont_ok) != prev_valve_cont_ok_) {
                // A channel went from OK to not OK
                edge = true;
            }
        }
        prev_valve_cont_ok_ = pkt.valve_cont_ok;

        return edge;
    }
};

REGISTER_AVIONICS_DEVICE(DevFsPowerHealth);

}  // namespace avionics

#endif  // DEV_FS_POWER_HEALTH_H_
