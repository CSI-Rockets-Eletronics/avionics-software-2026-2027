#pragma once

#include "avionics.h"
#include "packets.h"
#include "utils.h"
#include "pt_acquisition.h"

using namespace avionics;

// Shared struct used by both DevFsLoxGn2Transducers and DevEregControl.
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

class DevFsLoxGn2Transducers : public Device {
   public:
    // FW2026: PT acquisition via dual ADS131M08 ADCs (16 channels total)
    // Channels are accessed via pt_acquisition_.GetChannel(index)
    // Channel assignments defined in fs_board_config.h kPtChannels[]
    PtAcquisition pt_acquisition_;

    void Setup() override {
        Serial.println("    DevFsLoxGn2Transducers::Setup() - Starting");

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

        Serial.println("    DevFsLoxGn2Transducers::Setup() - Complete");
    }

    void Loop() override {
        // FW2026: Read all 16 PT channels from dual ADS131M08 ADCs
        // Data ready check is non-blocking - reads when new data available
        if (pt_acquisition_.DataReady()) {
            pt_acquisition_.ReadAll();
        }

        transducers_freq_logger.Tick();

        FsCommandPacket command_packet;
        FsStatePacket state_packet;
        EregStateData ereg_state_data;
        FsThermocouplesPacket thermo_packet;
        CapFillPacket cap_fill_packet;

        // Process multiple messages per loop to drain queue faster
        // This prevents queue overflow when multiple devices send simultaneously
        constexpr int kMaxMessagesPerLoop = 100;
        for (int i = 0; i < kMaxMessagesPerLoop; i++) {
            int result = Receive(&command_packet, &state_packet, &ereg_state_data, &thermo_packet, &cap_fill_packet);

            if (result == -1) {
                // No more messages in queue
                break;
            }

            switch (result) {
                case 0:
                    Serial.print("[GN2 TRANSDUCERS] Received FsCommandPacket, command: ");
                    Serial.println(static_cast<int>(command_packet.command));

                    // Forward EREG commands to DevEregControl
                    if (command_packet.command == FsCommand::EREG_CLOSED ||
                        command_packet.command == FsCommand::EREG_STAGE_1 ||
                        command_packet.command == FsCommand::EREG_STAGE_2) {
                        Serial.println("[GN2 TRANSDUCERS] Forwarding EREG command to DevEregControl");
                        Send(DeviceType::DevEregControl, command_packet);
                    }

                    if (command_packet.command == FsCommand::RESTART) {
                        Die("Restarting by command");
                    }
                    if (command_packet.command == FsCommand::RECALIBRATE_TRANSDUCERS) {
                        Recalibrate();
                    }
                    break;
                case 1:
                    SendToPi(state_packet);
                    break;
                case 2:
                    // Received EREG state from DevEregControl
                    ereg_state_ = ereg_state_data;
                    break;
                case 3:
                    // Received thermocouple data from DevFsThermocouples
                    SendToPi(thermo_packet);
                    break;
                case 4:
                    // Received cap fill data from DevCapFill
                    SendToPi(cap_fill_packet);
                    break;
            }
        }

        // Rate limit transducer packet transmission to prevent overwhelming serial to Pi
        // Send at 50 Hz (every 20ms) - still fast enough for real-time monitoring
        static unsigned long last_transducers_send_ms = 0;
        unsigned long current_ms = millis();

        if (current_ms - last_transducers_send_ms >= kTransducersPacketIntervalMs) {
            // Create and send transducers packet AFTER processing received messages
            // so ereg_state_ contains the most up-to-date values
            //
            // FW2026: PT channel mapping defined in fs_board_config.h kPtChannels[]
            // Using channels 0-5 as placeholders until Joss assigns actual functions
            FsLoxGn2TransducersPacket fs_transducers_packet{
                .ts = micros(),
                .oxtank_1 = pt_acquisition_.GetChannel(0).GetLatestPsi(),
                .oxtank_2 = pt_acquisition_.GetChannel(1).GetLatestPsi(),
                .copv_1 = pt_acquisition_.GetChannel(2).GetLatestPsi(),
                .copv_2 = pt_acquisition_.GetChannel(3).GetLatestPsi(),
                .pilot_pres = pt_acquisition_.GetChannel(4).GetLatestPsi(),
                .qd_pres = pt_acquisition_.GetChannel(5).GetLatestPsi(),
                .ereg_closed = ereg_state_.ereg_closed,
                .ereg_stage_1 = ereg_state_.ereg_stage_1,
                .ereg_stage_2 = ereg_state_.ereg_stage_2,
                .current_angle = ereg_state_.current_angle,
                .p_cont = ereg_state_.p_cont,
                .i_cont = ereg_state_.i_cont,
                .d_cont = ereg_state_.d_cont,
            };

            SendToPi(fs_transducers_packet);
            last_transducers_send_ms = current_ms;
        }
    }

    void Recalibrate() {
        // FW2026: Recalibrate all 16 PT channels
        pt_acquisition_.Recalibrate(kCalibrateSamples);
    }

    template <typename T>
    void SendToPi(const T& data) {
        // Send to DevFsPiPacketBroadcaster on FsPower, which forwards to Pi
        Send(DeviceType::DevFsPiPacketBroadcaster, data);
    }

    // Public accessors for DevEregControl to read PT channels
    // These use the eReg PT assignments from fs_board_config.h
    PtChannel& GetEregUpperChannel() { return pt_acquisition_.GetEregUpperChannel(); }
    PtChannel& GetEregLowerChannel() { return pt_acquisition_.GetEregLowerChannel(); }

   private:
    utils::FrequencyLogger transducers_freq_logger{"Transducers"};

    EregStateData ereg_state_;

    static constexpr int kCalibrateSamples = 100;
    static constexpr unsigned long kTransducersPacketIntervalMs = 20;  // 50 Hz
};

REGISTER_AVIONICS_DEVICE(DevFsLoxGn2Transducers);
