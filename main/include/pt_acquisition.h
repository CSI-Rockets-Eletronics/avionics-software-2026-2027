#ifndef PT_ACQUISITION_H_
#define PT_ACQUISITION_H_

// PtAcquisition - Pressure Transducer Acquisition Task
//
// Per FW2026 plan Section 3.7:
// - Two ADS131M08 ADCs: primary (PT1-8) and backup (PT9-16)
// - 1953.125 SPS per channel (8 MHz CLKIN, OSR 2048)
// - CLKIN generated via LEDC on IO35
// - Shared SYNC/RESET on IO21
// - SPI2/FSPI with separate CS and DRDY per ADC
// - Acquisition task pinned to core 1, priority above link RX tasks
// - Every 5 samples: pack FsPtsRawPacket and SendToPi (non-blocking)

#include <Arduino.h>
#include <SPI.h>
#include <ADS131M08.h>

#include "fs_board_config.h"
#include "pt_channel.h"

namespace avionics {

class PtAcquisition {
   public:
    static constexpr int kNumAdcs = 2;
    static constexpr int kChannelsPerAdc = 8;
    static constexpr int kTotalChannels = kNumAdcs * kChannelsPerAdc;
    static constexpr int kSamplesPerRawPacket = 5;

    // ADC indices
    static constexpr int kPrimaryAdc = 0;  // PT1-8
    static constexpr int kBackupAdc = 1;   // PT9-16

    PtAcquisition() {
        // Initialize all 16 PT channels from config
        for (int i = 0; i < kTotalChannels; i++) {
            const auto& cfg = kPtChannels[i];
            channels_[i] = PtChannel(cfg.name, i, cfg.psi_per_volt);
            channels_[i].SetCalibration(cfg.gain_cal, cfg.offset_cal);
        }
    }

    bool Begin() {
        Serial.println("PtAcquisition: Initializing...");

        // Initialize SPI bus (SPI2/FSPI)
        spi_.begin(kPtSclkPin, kPtMisoPin, kPtMosiPin);

        // Create ADS131M08 instances
        // Primary ADC: PT1-8
        adc_primary_ = new ADS131M08(
            kPtClkOutPin,      // CLKIN from LEDC
            kPtCsPrimPin,      // CS
            kPtDrdyPrimPin,    // DRDY
            kPtMosiPin,        // MOSI
            kPtMisoPin,        // MISO
            kPtSclkPin,        // SCLK
            kPtSyncResetPin,   // SYNC/RESET (primary controls it)
            &spi_
        );

        // Backup ADC: PT9-16
        adc_backup_ = new ADS131M08(
            -1,                // No CLKIN (shared with primary)
            kPtCsBckPin,       // CS
            kPtDrdyBckPin,     // DRDY
            kPtMosiPin,        // MOSI
            kPtMisoPin,        // MISO
            kPtSclkPin,        // SCLK
            -1,                // No SYNC/RESET (shared with primary)
            &spi_
        );

        // Initialize primary ADC (which also starts CLKIN and handles SYNC/RESET)
        if (!adc_primary_->begin()) {
            Serial.println("PtAcquisition: Primary ADC init failed");
            return false;
        }
        Serial.println("PtAcquisition: Primary ADC initialized");

        // Initialize backup ADC
        if (!adc_backup_->begin()) {
            Serial.println("PtAcquisition: Backup ADC init failed");
            return false;
        }
        Serial.println("PtAcquisition: Backup ADC initialized");

        // Configure both ADCs for specified OSR and gain 1
        // kPtOsrValue from fs_board_config.h: 0=128, 1=256, 2=512, 3=1024, 4=2048
        adc_primary_->setOSR(static_cast<ADS131_OSR_t>(kPtOsrValue));
        adc_primary_->setGain(ADS131_GAIN_1X);
        adc_backup_->setOSR(static_cast<ADS131_OSR_t>(kPtOsrValue));
        adc_backup_->setGain(ADS131_GAIN_1X);

        // Drain FIFOs after configuration
        adc_primary_->drainFIFO();
        adc_backup_->drainFIFO();

        // Initial calibration
        Serial.println("PtAcquisition: Calibrating...");
        adc_primary_->calibrate(100);
        adc_backup_->calibrate(100);

        initialized_ = true;
        Serial.println("PtAcquisition: Initialization complete");
        return true;
    }

    // Check if primary ADC has data ready
    bool DataReady() const {
        return initialized_ && adc_primary_->isDataReady();
    }

    // Read both ADCs and update all 16 channels
    // Returns true if read was successful
    bool ReadAll() {
        if (!initialized_) return false;

        ADS131M08_Data primary_data, backup_data;

        // Read primary ADC (PT1-8)
        if (!adc_primary_->readData(primary_data)) {
            spi_crc_errors_[kPrimaryAdc]++;
            return false;
        }

        // Read backup ADC (PT9-16)
        if (!adc_backup_->readData(backup_data)) {
            spi_crc_errors_[kBackupAdc]++;
            return false;
        }

        // Update channels with new readings
        for (int ch = 0; ch < kChannelsPerAdc; ch++) {
            // Primary ADC channels (0-7 -> PT1-8)
            int32_t raw_prim = primary_data.ch[ch];
            float volts_prim = ConvertToVolts(raw_prim, channels_[ch]);
            channels_[ch].UpdateFromAdc(raw_prim, volts_prim);

            // Backup ADC channels (0-7 -> PT9-16)
            int ch_bck = ch + kChannelsPerAdc;
            int32_t raw_bck = backup_data.ch[ch];
            float volts_bck = ConvertToVolts(raw_bck, channels_[ch_bck]);
            channels_[ch_bck].UpdateFromAdc(raw_bck, volts_bck);

            // Store raw codes for FsPtsRawPacket
            latest_raw_codes_[ch] = raw_prim;
            latest_raw_codes_[ch_bck] = raw_bck;
        }

        samples_total_++;
        return true;
    }

    // Recalibrate all channels (sets zero offset)
    void Recalibrate(int sample_count = 100) {
        Serial.println("PtAcquisition: Recalibrating all channels...");

        // Collect samples for each channel
        std::vector<float> samples[kTotalChannels];
        for (int i = 0; i < kTotalChannels; i++) {
            samples[i].reserve(sample_count);
        }

        // Read samples
        for (int s = 0; s < sample_count; s++) {
            // Wait for data ready
            while (!DataReady()) {
                delayMicroseconds(100);
            }

            if (ReadAll()) {
                for (int ch = 0; ch < kTotalChannels; ch++) {
                    // Get raw voltage (before zero offset)
                    float volts = channels_[ch].GetLatestVolts() +
                                  channels_[ch].GetZeroVolts();
                    samples[ch].push_back(volts);
                }
            }
        }

        // Set zero offset for each channel to median of samples
        for (int ch = 0; ch < kTotalChannels; ch++) {
            if (!samples[ch].empty()) {
                float median = PtMedian(samples[ch]);
                channels_[ch].SetZero(median);
            }
        }

        Serial.println("PtAcquisition: Recalibration complete");
    }

    // Getters
    PtChannel& GetChannel(int index) { return channels_[index]; }
    const PtChannel& GetChannel(int index) const { return channels_[index]; }

    // Named channel accessors for eReg compatibility
    // These return references to the channels assigned for eReg feedback
    PtChannel& GetEregUpperChannel() {
        int idx = kEregUpperPt >= 0 ? kEregUpperPt : 0;
        return channels_[idx];
    }
    PtChannel& GetEregLowerChannel() {
        int idx = kEregLowerPt >= 0 ? kEregLowerPt : 0;
        return channels_[idx];
    }

    uint32_t GetSamplesTotal() const { return samples_total_; }
    uint32_t GetSpiCrcErrors(int adc) const { return spi_crc_errors_[adc]; }
    uint32_t GetDrdyOverruns() const { return drdy_overruns_; }
    bool IsInitialized() const { return initialized_; }

    // Get raw codes for FsPtsRawPacket
    const int32_t* GetLatestRawCodes() const { return latest_raw_codes_; }

   private:
    SPIClass spi_{FSPI};
    ADS131M08* adc_primary_ = nullptr;
    ADS131M08* adc_backup_ = nullptr;
    bool initialized_ = false;

    PtChannel channels_[kTotalChannels];
    int32_t latest_raw_codes_[kTotalChannels] = {0};

    // Statistics
    uint32_t samples_total_ = 0;
    uint32_t spi_crc_errors_[kNumAdcs] = {0, 0};
    uint32_t drdy_overruns_ = 0;

    // Convert raw ADC code to voltage at PT output
    // Accounts for divider ratio and per-channel calibration
    float ConvertToVolts(int32_t raw_code, const PtChannel& channel) {
        // ADS131M08: FSR = ±1.2V at gain 1, 24-bit (2^23 codes)
        // V_adc = raw × (1.2 / 2^23)
        constexpr float kLsbVolts = 1.2f / 8388608.0f;
        float v_adc = (float)raw_code * kLsbVolts;

        // Apply per-channel calibration
        float v_cal = v_adc * channel.GetGainCal() + channel.GetOffsetCal();

        // Convert from ADC voltage to PT output voltage via divider
        // V_pt = V_adc / k where k = 0.19968
        float v_pt = v_cal / kPtDividerRatio;

        return v_pt;
    }
};

}  // namespace avionics

#endif  // PT_ACQUISITION_H_
