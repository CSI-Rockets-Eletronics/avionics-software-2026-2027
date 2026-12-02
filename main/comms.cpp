#include "comms.h"

#include <esp_mac.h>

#include "avionics.h"

namespace avionics {

MacAddress::MacAddress() {}

MacAddress::MacAddress(std::string str_address) {
    if (str_address.size() != 17) {
        Die("Invalid MAC address");
    }
    for (size_t i = 0; i < 6; i++) {
        bytes_[i] = std::stoi(str_address.substr(i * 3, 2), nullptr, 16);
    }
}

std::string MacAddress::ToString() const {
    char buf[18];
    snprintf(buf, sizeof(buf), "%02x:%02x:%02x:%02x:%02x:%02x", bytes_[0],
             bytes_[1], bytes_[2], bytes_[3], bytes_[4], bytes_[5]);
    return buf;
}

void MacAddress::CopyInto(uint8_t* dest) const {
    memcpy(dest, bytes_.data(), bytes_.size());
}

uint8_t* MacAddress::Data() { return bytes_.data(); }

const uint8_t* MacAddress::ReadData() const { return bytes_.data(); }

bool MacAddress::operator==(const MacAddress& other) const {
    return bytes_ == other.bytes_;
}

MacAddress GetThisMacAddress() {
    MacAddress this_mac_address;
    if (esp_read_mac(this_mac_address.Data(), ESP_MAC_WIFI_STA) != ESP_OK) {
        Die("Failed to get MAC address");
    }
    return this_mac_address;
}

// UART link for inter-node communication
static HardwareSerial* uart_link = nullptr;
static ReceiveCallback on_receive_cb = nullptr;
static bool uart_initialized = false;

static void UartRxTask(void* param) {
    static uint8_t rx_buffer[256];
    static size_t rx_index = 0;

    while (true) {
        while (uart_link->available()) {
            uint8_t byte = uart_link->read();

            if (rx_index < sizeof(rx_buffer)) {
                rx_buffer[rx_index++] = byte;
            } else {
                // buffer overflow - reset
                rx_index = 0;
                continue;
            }

            // check for delimiter [0xAA][0x55]
            if (rx_index >= 2 &&
                rx_buffer[rx_index - 2] == 0xAA &&
                rx_buffer[rx_index - 1] == 0x55) {

                // got complete packet (minus delimiter)
                size_t payload_len = rx_index - 2;
                if (payload_len > 0 && on_receive_cb) {
                    on_receive_cb(rx_buffer, payload_len);
                }
                rx_index = 0;
            }
        }
        vTaskDelay(1);
    }
}

void UartLinkSetup(ReceiveCallback on_receive, const std::string& node_name) {
    on_receive_cb = on_receive;

    MacAddress this_mac = GetThisMacAddress();
    Serial.print("MAC address: ");
    Serial.println(this_mac.ToString().c_str());

    // Configure UART based on which node we are
    // Note: Serial is USB CDC on ESP32-S3, use Serial1/Serial2 for UART
    if (node_name == "FsPower") {
        // FsPower UART1: RX=16, TX=17, 2Mbaud → FsAnalog
        Serial1.begin(2000000, SERIAL_8N1, 16, 17);
        uart_link = &Serial1;
        Serial.println("UART1 initialized (FsPower → FsAnalog)");
    } else if (node_name == "FsAnalog") {
        // FsAnalog UART1: RX=44, TX=43, 2Mbaud → FsPower
        Serial1.begin(2000000, SERIAL_8N1, 44, 43);
        uart_link = &Serial1;
        Serial.println("UART1 initialized (FsAnalog → FsPower)");
    } else if (node_name == "CapFill") {
        // CapFill uses default Serial for now
        // Will be configured for link to FsAnalog
        uart_link = nullptr;
        Serial.println("CapFill: no UART link configured");
    }

    if (uart_link != nullptr) {
        xTaskCreate(UartRxTask, "UartRx", 4096, nullptr, 5, nullptr);
    }

    uart_initialized = true;
}

void UartSend(const uint8_t* bytes, size_t len) {
    if (!uart_initialized || uart_link == nullptr) {
        return;
    }

    uart_link->write(bytes, len);
    // delimiter
    uart_link->write(0xAA);
    uart_link->write(0x55);
}

}  // namespace avionics
