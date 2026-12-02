#ifndef COMMS_H_
#define COMMS_H_

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>

namespace avionics {

// MAC address class - used for node identification at boot
class MacAddress {
   public:
    MacAddress();
    MacAddress(std::string str_address);
    std::string ToString() const;
    void CopyInto(uint8_t* dest) const;
    uint8_t* Data();
    const uint8_t* ReadData() const;

    bool operator==(const MacAddress& other) const;

   private:
    std::array<uint8_t, 6> bytes_;
};

using ReceiveCallback = std::function<void(uint8_t* data, int len)>;

// Get this device's MAC address (used for node identification)
MacAddress GetThisMacAddress();

// UART link setup - initializes inter-node communication
void UartLinkSetup(ReceiveCallback on_receive, const std::string& node_name);

// Send data to another node via UART
// Message format: [data][0xAA][0x55]
void UartSend(const uint8_t* bytes, size_t len);

}  // namespace avionics

#endif  // COMMS_H_
