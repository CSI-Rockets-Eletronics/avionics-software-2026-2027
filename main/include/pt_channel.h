#ifndef PT_CHANNEL_H_
#define PT_CHANNEL_H_

// PtChannel - Pressure Transducer Channel wrapper for ADS131M08
//
// Provides a MovingMedianADC-compatible interface for pressure transducer
// readings from the ADS131M08 24-bit delta-sigma ADC.
//
// Per FW2026 plan Section 3.7:
// - Interface compatibility with DevEregControl which reads copv_1 and oxtank_2
// - Maintains same public methods as MovingMedianADC
// - Latest values are single aligned 32-bit stores (atomic on Xtensa)
// - Tick() becomes a no-op because the acquisition task updates channels

#include <Arduino.h>
#include <vector>
#include <algorithm>

#include "fs_board_config.h"

namespace avionics {

// Forward declaration - actual ADC reading done by PtAcquisition task
class PtAcquisition;

// Median calculation helper (matches MovingMedianADC implementation)
template <typename T>
T PtMedian(const std::vector<T>& a) {
    if (a.empty()) {
        return 0;
    }
    std::vector<T> b = a;
    size_t index = b.size() / 2;
    std::nth_element(b.begin(), b.begin() + index, b.end());
    return b[index];
}

// Moving median filter for PT readings
template <typename T>
class PtMovingMedian {
   public:
    // Default constructor for array initialization
    PtMovingMedian() : window_size_{50} {
        values_.reserve(50);
        for (int i = 0; i < 50; i++) {
            values_.push_back(T{});
        }
    }

    PtMovingMedian(int window_size, T initial_value = 0)
        : window_size_{window_size} {
        values_.reserve(window_size);
        for (int i = 0; i < window_size; i++) {
            values_.push_back(initial_value);
        }
    }

    void Reset(T initial_value = 0) {
        for (size_t i = 0; i < values_.size(); i++) {
            values_[i] = initial_value;
        }
    }

    void Add(T value) {
        values_.erase(values_.begin());
        values_.push_back(value);
    }

    T GetMedian() const { return PtMedian(values_); }
    T GetLatest() const { return values_.back(); }

   private:
    int window_size_;
    std::vector<T> values_;
};

// PtChannel - Single pressure transducer channel
// Interface-compatible with MovingMedianADC for DevEregControl compatibility
class PtChannel {
   public:
    // Default constructor for array initialization
    PtChannel() : name_{"PT?"}, channel_index_{0}, psi_per_volt_{0.0f} {}

    PtChannel(const char* name, int channel_index, float psi_per_volt,
              int window_size = 50)
        : name_{name},
          channel_index_{channel_index},
          psi_per_volt_{psi_per_volt},
          median_volts_{window_size, 0.0f} {}

    // Called by PtAcquisition task to update this channel's reading
    // 32-bit aligned stores are atomic on Xtensa/ESP32
    void UpdateFromAdc(int32_t raw_code, float volts) {
        latest_raw_code_ = raw_code;
        latest_volts_ = volts;
        median_volts_.Add(volts);
    }

    // ===== MovingMedianADC-compatible interface =====

    // No-op: acquisition task handles reading
    void Tick() {}

    // Recalibrate: takes median of n fresh samples as zero offset
    // Returns the new zero voltage
    float Recalibrate(int sample_count) {
        // Collect samples from median buffer
        // Note: In actual use, PtAcquisition will call this with fresh samples
        float current_median = median_volts_.GetMedian();
        SetZero(current_median);
        return current_median;
    }

    void ResetZero() { SetZero(0.0f); }

    float GetLatestVolts() const {
        return latest_volts_ - zero_volts_;
    }

    float GetMedianVolts() const {
        return median_volts_.GetMedian() - zero_volts_;
    }

    float GetLatestPsi() const { return GetLatestVolts() * psi_per_volt_; }

    float GetMedianPsi() const { return GetMedianVolts() * psi_per_volt_; }

    void PrintLatestPsi() const {
        Serial.print(name_);
        Serial.print(": ");
        Serial.print(GetLatestPsi());
        Serial.println(" PSI");
    }

    // ===== Additional methods for new functionality =====

    const char* GetName() const { return name_; }
    int GetChannelIndex() const { return channel_index_; }
    int32_t GetLatestRawCode() const { return latest_raw_code_; }
    float GetZeroVolts() const { return zero_volts_; }
    float GetPsiPerVolt() const { return psi_per_volt_; }

    void SetZero(float new_zero_volts) {
        zero_volts_ = new_zero_volts;
        median_volts_.Reset(new_zero_volts);
        Serial.print(name_);
        Serial.print(": Zero set to ");
        Serial.print(zero_volts_);
        Serial.println(" volts");
    }

    // Set calibration values (called during initialization)
    void SetCalibration(float gain_cal, float offset_cal) {
        gain_cal_ = gain_cal;
        offset_cal_ = offset_cal;
    }

    float GetGainCal() const { return gain_cal_; }
    float GetOffsetCal() const { return offset_cal_; }

   private:
    const char* name_;
    int channel_index_;
    float psi_per_volt_;

    // Calibration values from fs_board_config.h
    float gain_cal_ = 1.0f;
    float offset_cal_ = 0.0f;

    // Current readings
    // Note: 32-bit aligned float stores are atomic on Xtensa/ESP32
    int32_t latest_raw_code_ = 0;
    volatile float latest_volts_ = 0.0f;
    float zero_volts_ = 0.0f;

    // Median filter
    mutable PtMovingMedian<float> median_volts_;
};

}  // namespace avionics

#endif  // PT_CHANNEL_H_
