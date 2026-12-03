#ifndef NODE_CONFIG_H_
#define NODE_CONFIG_H_

#include "avionics.h"

namespace avionics {

static Node fs_power{
    "FsPower",
    MacAddress{"50:78:7d:35:1f:8c"},
    {
        DeviceType::DevFsRelays,
        DeviceType::DevFsPiPacketBroadcaster,  // Pi link now on FsPower
        DeviceType::DevFsPowerHealth,          // FW2026: health monitoring
    },
};

static Node fs_analog{
    "FsAnalog",
    MacAddress{"50:78:7d:35:20:48"},
    {
        DeviceType::DevFsPressureTransducers,
        DeviceType::DevEregControl,
        DeviceType::DevFsThermocouples,
        DeviceType::DevFsAnalogHealth,
    },
};

static Node cap_fill{
    "CapFill",
    MacAddress{"10:51:db:46:02:b8"},
    {
        DeviceType::DevCapFill,
    },
};

}  // namespace avionics

#endif  // NODE_CONFIG_H_
