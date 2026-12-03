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
        FsPressureTransducersPacket transducers_packet;  // 51 bytes
        FsStatePacket state_packet;                     // 14 bytes
        FsThermocouplesPacket thermo_packet;           // 25 bytes
        CapFillPacket cap_fill_packet;                  // 17 bytes
        // FW2026: Health packets
        FsPowerHealthPacket power_health_packet;        // 100 bytes
        FsAnalogHealthPacket analog_health_packet;      // 89 bytes

        constexpr int kMaxMessagesPerLoop = 100;
        for (int i = 0; i < kMaxMessagesPerLoop; i++) {
            int result = Receive(&transducers_packet, &state_packet,
                                 &thermo_packet, &cap_fill_packet,
                                 &power_health_packet, &analog_health_packet);
            if (result == -1) break;

            switch (result) {
                case 0:
                    SendToPi(transducers_packet);
                    break;
                case 1:
                    SendToPi(state_packet);
                    break;
                case 2:
                    SendToPi(thermo_packet);
                    break;
                case 3:
                    SendToPi(cap_fill_packet);
                    break;
                case 4:
                    SendToPi(power_health_packet);
                    break;
                case 5:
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

            // relays has the highest priority
            // Local - no delays needed between these
            Serial.println("[PI RX] Sending to DevEregControl (local)");
            Send(DeviceType::DevEregControl, *command_packet);

            Serial.println("[PI RX] Sending to DevFsPressureTransducers (local)");
            Send(DeviceType::DevFsPressureTransducers, *command_packet);

            // Send to relays (ESP-NOW for now, will be UART later)
            Serial.println("[PI RX] Sending to DevFsRelays");
            Send(DeviceType::DevFsRelays, *command_packet);

            Serial.println("[PI RX] Command broadcast complete");
        } else {
            Serial.print("[PI RX] Unknown packet from Raspberry Pi (expected ");
            Serial.print(sizeof(FsCommandPacket));
            Serial.println(" bytes for FsCommandPacket)");
        }
    }

   private:
    // time to allow Send() to complete
    static const int kSendWaitMs = 500;

    static const int kPiSerialRxPin = 15;  // ESP32 RX <- Pi TX (FsPower UART2)
    static const int kPiSerialTxPin = 7;   // ESP32 TX -> Pi RX (FsPower UART2)

    static const unsigned long kPiSerialBaud = 2000000;  // 2Mbaud for Pi link

    // just VS code intellisense being dumb; Serial2 is accessible globally
    HardwareSerial Serial2{2};

    // assumes Serial2 is initialized elsewhere to communicate with the
    // Raspberry Pi
    utils::SerialPacketReader pi_packet_reader{
        Serial2, [this](const uint8_t* buffer, size_t size) {
            OnPiPacket(buffer, size);
        }};
};

REGISTER_AVIONICS_DEVICE(DevFsPiPacketBroadcaster);
