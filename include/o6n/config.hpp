#pragma once

#include "o6n/safety_manager.hpp"
#include <string>
#include <vector>

namespace o6n {
struct BusConfig {
    std::string name, type, address;
    int frequency_hz;
};
struct DeviceConfig {
    std::string name, type, bus;
    std::vector<int> addresses;
    bool read_only = true;
};
struct Config {
    Timing timing{Period{10}, Period{5}, Period{500}, Period{500}};
    std::vector<BusConfig> buses;
    std::vector<DeviceConfig> devices;
};
Config load_config(const std::string& path);
} // namespace o6n
