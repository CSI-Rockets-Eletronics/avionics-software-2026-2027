#pragma once

#include "avionics.h"
#include "packets.h"
#include "utils.h"
#include "pt_acquisition.h"

using namespace avionics;

// Shared struct used by both DevFsPressureTransducers and DevEregControl.
// Must be defined before either class so both sides of Send/Receive
// are guaranteed to use the identical type.
struct EregStateData {
    bool ereg_closed;
    bool ereg_stage_1;
    bool ereg_stage_2;
    float current_angle;
    float p_cont;
    float i_cont;
    float d_cont;
};

class DevFsPressureTransducers : public Device {
   public:
    // FW2026: PT acquisition via dual ADS131M08 ADCs (16 channels total)
    // Channels are accessed via pt_acquisition_.GetChannel(index)
    // Channel assignments defined in fs_board_config.h kPtChannels[]
    PtAcquisition pt_acquisition_;

    void Setup() override {
        Serial.println("    DevFsPressureTransducers::Setup() - Starting");

        // FW2026: Initialize ADS131M08 dual ADC system
        if (!pt_acquisition_.Begin()) {
            Die("PtAcquisition initialization failed");
        }

        Serial.println("    Calibrating transducers (this may take a moment)...");
        Recalibrate();
        Serial.println("    Transducers calibrated");

        // Initialize EREG state to CLOSED (safe default)
        ereg_state_.ereg_closed = true;
        ereg_state_.ereg_stage_1 = false;
        ereg_state_.ereg_stage_2 = false;
        ereg_state_.current_angle = 0.0f;
        ereg_state_.p_cont = 0.0f;
        ereg_state_.i_cont = 0.0f;
        ereg_state_.d_cont = 0.0f;

        Serial.println("    DevFsPressureTransducers::Setup() - Complete");
    }

    void Loop() override {
        // FW2026: Read all 16 PT channels from dual ADS131M08 ADCs
        // Data ready check is non-blocking - reads when new data available
        if (pt_acquisition_.DataReady()) {
            if (pt_acquisition_.ReadAll()) {
                sample_count_++;

                // Every 5 samples, send raw packet (390.6 Hz at 1953 SPS)
                if (sample_count_ % kSamplesPerRawPacket == 0) {
                    SendRawPacket();
                }
            }
        }

        transducers_freq_logger_.Tick();

        // Process incoming messages
        FsCommandPacket command_packet;
        FsStatePacket state_packet;
        EregStateData ereg_state_data;
        FsTcsPacket tcs_packet;
        CapFillPacket cap_fill_packet;

        // Process multiple messages per loop to drain queue faster
        constexpr int kMaxMessagesPerLoop = 100;
        for (int i = 0; i < kMaxMessagesPerLoop; i++) {
            int result = Receive(&command_packet, &state_packet, &ereg_state_data,
                                 &tcs_packet, &cap_fill_packet);

            if (result == -1) {
                break;
            }

            switch (result) {
                case 0:
                    Serial.print("[PT] Received FsCommandPacket, command: ");
                    Serial.println(static_cast<int>(command_packet.command));

                    // Forward EREG commands to DevEregControl
                    if (command_packet.command == FsCommand::EREG_CLOSED ||
                        command_packet.command == FsCommand::EREG_STAGE_1 ||
                        command_packet.command == FsCommand::EREG_STAGE_2) {
                        Serial.println("[PT] Forwarding EREG command to DevEregControl");
                        Send(DeviceType::DevEregControl, command_packet);
                    }

                    if (command_packet.command == FsCommand::RESTART) {
                        Die("Restarting by command");
                    }
                    if (command_packet.command == FsCommand::RECALIBRATE_TRANSDUCERS) {
                        Recalibrate();
                        SendCalibrationPacket();  // Send immediately after recalibrate
                    }
                    break;
                case 1:
                    // State packet from relays - forward to Pi
                    SendToPi(state_packet);
                    break;
                case 2:
                    // Received EREG state from DevEregControl
                    ereg_state_ = ereg_state_data;
                    break;
                case 3:
                    // Received TC data from DevFsThermocouples - forward to Pi
                    SendToPi(tcs_packet);
                    break;
                case 4:
                    // Received cap fill data from DevCapFill - forward to Pi
                    SendToPi(cap_fill_packet);
                    break;
            }
        }

        unsigned long current_ms = millis();

        // Send FsPtsPacket at 50 Hz (all 16 PT channels as PSI)
        if (current_ms - last_pts_send_ms_ >= kPtsPacketIntervalMs) {
            SendPtsPacket();
            last_pts_send_ms_ = current_ms;
        }

        // Send FsEregPacket at 50 Hz
        if (current_ms - last_ereg_send_ms_ >= kEregPacketIntervalMs) {
            SendEregPacket();
            last_ereg_send_ms_ = current_ms;
        }

        // Send FsPtCalPacket at 1 Hz
        if (current_ms - last_cal_send_ms_ >= kCalPacketIntervalMs) {
            SendCalibrationPacket();
            last_cal_send_ms_ = current_ms;
        }
    }

    void Recalibrate() {
        // FW2026: Recalibrate all 16 PT channels
        pt_acquisition_.Recalibrate(kCalibrateSamples);
    }

    // Public accessors for DevEregControl to read PT channels
    PtChannel& GetEregUpperChannel() { return pt_acquisition_.GetEregUpperChannel(); }
    PtChannel& GetEregLowerChannel() { return pt_acquisition_.GetEregLowerChannel(); }

   private:
    utils::FrequencyLogger transducers_freq_logger_{"PressureTransducers"};

    EregStateData ereg_state_;

    // Timing
    unsigned long last_pts_send_ms_ = 0;
    unsigned long last_ereg_send_ms_ = 0;
    unsigned long last_cal_send_ms_ = 0;

    // Raw packet accumulation
    uint32_t sample_count_ = 0;
    uint32_t raw_packet_sample_index_ = 0;
    FsPtsRawPacket raw_packet_buffer_;
    int raw_sample_slot_ = 0;

    // Constants
    static constexpr int kCalibrateSamples = 100;
    static constexpr unsigned long kPtsPacketIntervalMs = 20;    // 50 Hz
    static constexpr unsigned long kEregPacketIntervalMs = 20;   // 50 Hz
    static constexpr unsigned long kCalPacketIntervalMs = 1000;  // 1 Hz
    static constexpr int kSamplesPerRawPacket = 5;

    template <typename T>
    void SendToPi(const T& data) {
        Send(DeviceType::DevFsPiPacketBroadcaster, data);
    }

    void SendPtsPacket() {
        FsPtsPacket pkt;
        pkt.ts = esp_timer_get_time();
        for (int i = 0; i < 16; i++) {
            pkt.psi[i] = pt_acquisition_.GetChannel(i).GetLatestPsi();
        }
        SendToPi(pkt);
    }

    void SendEregPacket() {
        FsEregPacket pkt{
            .ts = static_cast<uint64_t>(esp_timer_get_time()),
            .ereg_closed = ereg_state_.ereg_closed,
            .ereg_stage_1 = ereg_state_.ereg_stage_1,
            .ereg_stage_2 = ereg_state_.ereg_stage_2,
            .current_angle = ereg_state_.current_angle,
            .p_cont = ereg_state_.p_cont,
            .i_cont = ereg_state_.i_cont,
            .d_cont = ereg_state_.d_cont,
        };
        SendToPi(pkt);
    }

    void SendRawPacket() {
        // Build raw packet with last 5 samples
        // Note: This is called every 5 samples from the acquisition loop
        const int32_t* raw_codes = pt_acquisition_.GetLatestRawCodes();

        FsPtsRawPacket pkt;
        pkt.ts_us_first = esp_timer_get_time();
        pkt.first_sample_index = sample_count_ - kSamplesPerRawPacket;

        // Pack current sample into all 5 slots (simplified - real impl would buffer)
        // For now, we send the latest reading repeated 5 times
        // TODO: Proper circular buffer in PtAcquisition for 5-sample batching
        for (int sample = 0; sample < 5; sample++) {
            for (int ch = 0; ch < 16; ch++) {
                int32_t code = raw_codes[ch];
                // Pack 24-bit signed code as 3 bytes little-endian
                pkt.code[sample][ch][0] = (code >> 0) & 0xFF;
                pkt.code[sample][ch][1] = (code >> 8) & 0xFF;
                pkt.code[sample][ch][2] = (code >> 16) & 0xFF;
            }
        }

        SendToPi(pkt);
    }

    void SendCalibrationPacket() {
        FsPtCalPacket pkt;
        pkt.ts = esp_timer_get_time();

        for (int i = 0; i < 16; i++) {
            const PtChannel& ch = pt_acquisition_.GetChannel(i);
            pkt.zero_volts[i] = ch.GetZeroVolts();
            // volts_per_code = (1.2V / 2^23) / divider_ratio * gain_cal
            // At gain 1, LSB = 1.2V / 8388608 = 143.05 nV
            // After divider (0.19968): ~716.5 nV per code at PT
            pkt.volts_per_code[i] = (1.2f / 8388608.0f) / kPtDividerRatio * ch.GetGainCal();
            pkt.psi_per_volt[i] = ch.GetPsiPerVolt();
        }

        SendToPi(pkt);
    }
};

REGISTER_AVIONICS_DEVICE(DevFsPressureTransducers);
