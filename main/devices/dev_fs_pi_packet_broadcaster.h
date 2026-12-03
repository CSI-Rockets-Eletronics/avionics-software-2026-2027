#pragma once

#include "avionics.h"
#include "fs_board_config.h"
#include "packets.h"
#include "utils.h"

using namespace avionics;

class DevFsPiPacketBroadcaster : public Device {
   public:
    void Setup() override {
        Serial.println("    DevFsPiPacketBroadcaster::Setup() - Starting");
        Serial2.begin(kPiUartBaud, SERIAL_8N1, kPiUartRxPin, kPiUartTxPin);
        Serial.println("    DevFsPiPacketBroadcaster::Setup() - Complete");
    }

    void Loop() override {
        pi_packet_reader.Tick();

        // Forward telemetry packets from other devices to Pi
        // Note: Receive matches by size, all packet sizes must be unique
        // FW2026: Updated packet types
        FsPtsPacket pts_packet;                         // 72 bytes - 16 PT channels as PSI
        FsTcsPacket tcs_packet;                         // 37 bytes - 6 TC + CJC + open_mask
        FsEregPacket ereg_packet;                       // 27 bytes - eReg state
        FsStatePacket state_packet;                     // 14 bytes - relay states
        CapFillPacket cap_fill_packet;                  // 17 bytes - cap fill sensor
        FsPtsRawPacket pts_raw_packet;                  // 252 bytes - raw 24-bit PT codes
        FsPtCalPacket pt_cal_packet;                    // 200 bytes - PT calibration
        FsPowerHealthPacket power_health_packet;        // 100 bytes - FsPower health
        FsAnalogHealthPacket analog_health_packet;      // 89 bytes - FsAnalog health

        constexpr int kMaxMessagesPerLoop = 100;
        for (int i = 0; i < kMaxMessagesPerLoop; i++) {
            int result = Receive(&pts_packet, &tcs_packet, &ereg_packet,
                                 &state_packet, &cap_fill_packet,
                                 &pts_raw_packet, &pt_cal_packet,
                                 &power_health_packet, &analog_health_packet);
            if (result == -1) break;

            switch (result) {
                case 0:
                    SendToPi(pts_packet);
                    break;
                case 1:
                    SendToPi(tcs_packet);
                    break;
                case 2:
                    SendToPi(ereg_packet);
                    break;
                case 3:
                    SendToPi(state_packet);
                    break;
                case 4:
                    SendToPi(cap_fill_packet);
                    break;
                case 5:
                    SendToPi(pts_raw_packet);
                    break;
                case 6:
                    SendToPi(pt_cal_packet);
                    break;
                case 7:
                    SendToPi(power_health_packet);
                    break;
                case 8:
                    SendToPi(analog_health_packet);
                    break;
            }
        }
    }

    template <typename T>
    void SendToPi(const T& data) {
        const uint8_t* data_ptr = reinterpret_cast<const uint8_t*>(&data);
        Serial2.write(data_ptr, sizeof(data));
        Serial2.write(0xAA);
        Serial2.write(0x55);
    }

    void OnPiPacket(const uint8_t* buffer, size_t size) {
        Serial.print("[PI RX] Received packet from Raspberry Pi, size: ");
        Serial.print(size);
        Serial.print(" bytes, data: 0x");
        for (size_t i = 0; i < min(size, (size_t)8); i++) {
            if (buffer[i] < 0x10) Serial.print("0");
            Serial.print(buffer[i], HEX);
            Serial.print(" ");
        }
        Serial.println();

        if (size == sizeof(FsCommandPacket)) {
            FsCommandPacket* command_packet = (FsCommandPacket*)buffer;
            Serial.print("[PI RX] Broadcasting FsCommandPacket to other nodes, command: ");
            Serial.println(static_cast<int>(command_packet->command));

            // Send to devices - Send() auto-routes local vs UART
            // DevFsRelays is LOCAL (same ESP - FsPower)
            // DevEregControl and DevFsPressureTransducers are REMOTE (FsAnalog via UART)
            Serial.println("[PI RX] Sending to DevFsRelays (local)");
            Send(DeviceType::DevFsRelays, *command_packet);

            Serial.println("[PI RX] Sending to DevEregControl (via UART)");
            Send(DeviceType::DevEregControl, *command_packet);

            Serial.println("[PI RX] Sending to DevFsPressureTransducers (via UART)");
            Send(DeviceType::DevFsPressureTransducers, *command_packet);

            Serial.println("[PI RX] Command broadcast complete");
        } else {
            Serial.print("[PI RX] Unknown packet from Raspberry Pi (expected ");
            Serial.print(sizeof(FsCommandPacket));
            Serial.println(" bytes for FsCommandPacket)");
        }
    }

   private:
    // Serial2 for Pi communication (pins defined in fs_board_config.h)
    HardwareSerial Serial2{2};

    utils::SerialPacketReader pi_packet_reader{
        Serial2, [this](const uint8_t* buffer, size_t size) {
            OnPiPacket(buffer, size);
        }};
};

REGISTER_AVIONICS_DEVICE(DevFsPiPacketBroadcaster);
