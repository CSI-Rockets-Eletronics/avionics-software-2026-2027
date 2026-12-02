#pragma once

#include "avionics.h"
#include "packets.h"
#include "tc_channel.h"

using namespace avionics;

class DevFsThermocouples : public Device {
   private:
    // FW2026: TC acquisition via ADS124S08 ADC (6 differential channels)
    // Type E thermocouples with NIST ITS-90 polynomials
    // CJC via MCP9700 on IO4
    TcAcquisition tc_acquisition_;

    // SPI bus for TC ADC (SPI3/HSPI)
    SPIClass hspi_{HSPI};

    utils::FrequencyLogger thermocouples_freq_logger_{"Thermocouples"};

    // Rate limiting for packet transmission
    unsigned long last_packet_send_time_ = 0;
    static constexpr unsigned long kPacketSendIntervalMs = 100;  // 10 Hz

   public:
    void Setup() override {
        Serial.println("    DevFsThermocouples::Setup() - Starting");

        // Initialize SPI bus for ADS124S08
        hspi_.begin(kTcSclkPin, kTcMisoPin, kTcMosiPin);

        // Initialize TC acquisition system
        if (!tc_acquisition_.Begin(&hspi_)) {
            Die("TcAcquisition initialization failed");
        }

        Serial.println("    DevFsThermocouples::Setup() - Complete");
    }

    void Loop() override {
        // Read CJC first, then all TC channels
        tc_acquisition_.ReadAllChannels();

        // Periodically check for open thermocouples (burnout detection)
        static unsigned long last_open_check_ms = 0;
        unsigned long current_ms = millis();
        if (current_ms - last_open_check_ms >= 1000) {
            tc_acquisition_.DetectOpenChannels();
            last_open_check_ms = current_ms;
        }

        thermocouples_freq_logger_.Tick();

        // Rate limit packet transmission
        if (current_ms - last_packet_send_time_ >= kPacketSendIntervalMs) {
            // Build packet with all 6 TC readings
            // Map TC channels to packet fields based on physical assignment
            // TC1 = gn2_internal, TC2 = gn2_external, TC3 = lox_upper, TC4 = lox_lower
            FsThermocouplesPacket thermo_packet{
                .ts = micros(),
                .gn2_internal_celsius = CoalesceNaN(tc_acquisition_.GetChannel(0).GetLatestTempCelsius()),
                .gn2_external_celsius = CoalesceNaN(tc_acquisition_.GetChannel(1).GetLatestTempCelsius()),
                .lox_upper_celsius = CoalesceNaN(tc_acquisition_.GetChannel(2).GetLatestTempCelsius()),
                .lox_lower_celsius = CoalesceNaN(tc_acquisition_.GetChannel(3).GetLatestTempCelsius()),
                .dummy = 0,
            };

            // Send to DevFsLoxGn2Transducers for forwarding to Pi
            Send(DeviceType::DevFsLoxGn2Transducers, thermo_packet);
            last_packet_send_time_ = current_ms;
        }
    }

    // JSON doesn't allow NaN - convert to 0
    float CoalesceNaN(float value) { return isnan(value) ? 0.0f : value; }

    // Debug: Print all TC readings
    void PrintAllTemperatures() {
        Serial.println("--- Thermocouple Readings ---");
        for (int i = 0; i < TcAcquisition::kNumChannels; i++) {
            tc_acquisition_.GetChannel(i).PrintLatestTemp();
        }
        Serial.print("CJC: ");
        Serial.print(tc_acquisition_.GetCjcCelsius());
        Serial.println(" C");
    }
};

REGISTER_AVIONICS_DEVICE(DevFsThermocouples);
