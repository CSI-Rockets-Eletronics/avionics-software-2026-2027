#ifndef TC_CHANNEL_H_
#define TC_CHANNEL_H_

// TcChannel - Thermocouple Channel wrapper for ADS124S08
//
// Per FW2026 plan Section 3.8:
// - ADS124S08 on SPI3/HSPI
// - Type E thermocouples with NIST ITS-90 polynomials
// - PGA gain 64 (±39.06 mV)
// - Internal 2.5 V reference
// - VBIAS enabled on TC- inputs
// - CJC via MCP9700 on IO4
// - 6 TC channels cycling through input mux

#include <Arduino.h>
#include <PUADS124S08.h>
#include <Thermo.h>

#include "fs_board_config.h"

namespace avionics {

// Type E thermocouple converter using NIST polynomials
// The thermocouple library provides TypeE coefficients
class TypeEConverter {
   public:
    // Convert thermocouple voltage (in mV) to temperature (Celsius)
    // with cold junction compensation
    static float VoltageToTemperature(float tc_mv, float cjc_celsius) {
        // Use the thermocouple library's TypeE converter
        static Thermocouple<TypeE, Celsius> converter;

        // The library expects voltage in mV and CJC temp
        // temperature(voltage_mV, cjc_temp) returns hot junction temp
        return converter.temperature(tc_mv, cjc_celsius);
    }

    // Convert CJC sensor voltage to temperature
    // MCP9700: Vout = 500mV + 10mV/°C
    static float CjcVoltageToTemperature(float cjc_mv) {
        return (cjc_mv - kCjcOffsetMv) / kCjcMvPerC + kCjcOffsetC;
    }
};

// Single thermocouple channel
class TcChannel {
   public:
    TcChannel() : name_{"TC?"}, ain_pos_{0}, ain_neg_{1} {}

    TcChannel(const char* name, int ain_pos, int ain_neg)
        : name_{name}, ain_pos_{ain_pos}, ain_neg_{ain_neg} {}

    // Update reading from ADC (called by TC acquisition code)
    void UpdateReading(int32_t raw_code, float voltage_mv, float cjc_celsius) {
        latest_raw_code_ = raw_code;
        latest_voltage_mv_ = voltage_mv;
        latest_cjc_celsius_ = cjc_celsius;

        // Convert to temperature using Type E polynomials
        latest_temp_celsius_ = TypeEConverter::VoltageToTemperature(
            voltage_mv, cjc_celsius);
    }

    // Mark this channel as open (detected via burnout current)
    void SetOpen(bool is_open) { is_open_ = is_open; }

    // Getters
    const char* GetName() const { return name_; }
    int GetAinPos() const { return ain_pos_; }
    int GetAinNeg() const { return ain_neg_; }
    int32_t GetLatestRawCode() const { return latest_raw_code_; }
    float GetLatestVoltageMv() const { return latest_voltage_mv_; }
    float GetLatestTempCelsius() const { return latest_temp_celsius_; }
    float GetCjcCelsius() const { return latest_cjc_celsius_; }
    bool IsOpen() const { return is_open_; }

    void PrintLatestTemp() const {
        Serial.print(name_);
        Serial.print(": ");
        if (is_open_) {
            Serial.println("OPEN");
        } else {
            Serial.print(latest_temp_celsius_);
            Serial.println(" C");
        }
    }

   private:
    const char* name_;
    int ain_pos_;
    int ain_neg_;

    int32_t latest_raw_code_ = 0;
    float latest_voltage_mv_ = 0.0f;
    float latest_cjc_celsius_ = 25.0f;  // Default room temp
    float latest_temp_celsius_ = 0.0f;
    bool is_open_ = false;
};

// TC Acquisition manager for ADS124S08
// Cycles through 6 TC channels and reads CJC
class TcAcquisition {
   public:
    static constexpr int kNumChannels = 6;

    TcAcquisition()
        : channels_{
              TcChannel{kTcChannels[0].name, kTcChannels[0].ain_pos, kTcChannels[0].ain_neg},
              TcChannel{kTcChannels[1].name, kTcChannels[1].ain_pos, kTcChannels[1].ain_neg},
              TcChannel{kTcChannels[2].name, kTcChannels[2].ain_pos, kTcChannels[2].ain_neg},
              TcChannel{kTcChannels[3].name, kTcChannels[3].ain_pos, kTcChannels[3].ain_neg},
              TcChannel{kTcChannels[4].name, kTcChannels[4].ain_pos, kTcChannels[4].ain_neg},
              TcChannel{kTcChannels[5].name, kTcChannels[5].ain_pos, kTcChannels[5].ain_neg},
          } {}

    bool Begin(SPIClass* spi) {
        spi_ = spi;
        adc_ = PUADS124S08(kTcCsPin);
        adc_.setSPI(*spi);

        if (!adc_.reset()) {
            Serial.println("TcAcquisition: ADS124S08 reset failed");
            return false;
        }

        // Configure for thermocouple measurement
        // PGA gain 64 for ±39.06 mV range (Type E up to ~530°C)
        // Use internal 2.5V reference
        // Enable VBIAS on TC- inputs

        // Set data rate - balance between speed and noise
        // SPS20 gives good noise rejection with 50/60Hz filtering
        adc_.setdatarate(PUADS124S08::SPS20);

        // Set PGA delay for settling
        adc_.setdelay(PUADS124S08::TMOD64);

        initialized_ = true;
        Serial.println("TcAcquisition: ADS124S08 initialized");
        return true;
    }

    // Read CJC temperature from MCP9700 on IO4
    float ReadCjcTemperature() {
        int raw = analogReadMilliVolts(kCjcPin);
        cjc_celsius_ = TypeEConverter::CjcVoltageToTemperature((float)raw);
        return cjc_celsius_;
    }

    // Read one TC channel (call sequentially for all 6)
    bool ReadChannel(int channel_index) {
        if (!initialized_ || channel_index < 0 || channel_index >= kNumChannels) {
            return false;
        }

        TcChannel& ch = channels_[channel_index];

        // Select the differential input pair
        adc_.selpchannel(ch.GetAinPos(), false);  // Don't wait
        adc_.selnchannel(ch.GetAinNeg(), true);   // Wait for mux settling

        // Start conversion and wait
        adc_.start(true);

        // Read the value
        int32_t raw = adc_.getv();

        // Convert raw code to voltage (mV)
        // ADS124S08: 24-bit, PGA gain 64, 2.5V reference
        // LSB = 2.5V / (2^23) / 64 = ~18.63 nV
        // For mV: raw * (2500.0 / 8388608.0 / 64.0)
        constexpr float kLsbMv = 2500.0f / 8388608.0f / 64.0f;
        float voltage_mv = (float)raw * kLsbMv;

        // Update channel with CJC compensation
        ch.UpdateReading(raw, voltage_mv, cjc_celsius_);

        return true;
    }

    // Perform open-TC detection using burnout current sources
    // Call periodically (once per second per plan)
    void DetectOpenChannels() {
        // TODO: Implement burnout current detection per ADS124S08 datasheet
        // For now, channels are assumed connected
        open_mask_ = 0;
    }

    // Read all channels sequentially
    void ReadAllChannels() {
        // First read CJC
        ReadCjcTemperature();

        // Then read all TC channels
        for (int i = 0; i < kNumChannels; i++) {
            ReadChannel(i);
        }
    }

    // Getters
    TcChannel& GetChannel(int index) { return channels_[index]; }
    const TcChannel& GetChannel(int index) const { return channels_[index]; }
    float GetCjcCelsius() const { return cjc_celsius_; }
    uint8_t GetOpenMask() const { return open_mask_; }
    bool IsInitialized() const { return initialized_; }

   private:
    PUADS124S08 adc_;
    SPIClass* spi_ = nullptr;
    bool initialized_ = false;

    TcChannel channels_[kNumChannels];
    float cjc_celsius_ = 25.0f;
    uint8_t open_mask_ = 0;  // Bit N = 1 if TC N is open
};

}  // namespace avionics

#endif  // TC_CHANNEL_H_
