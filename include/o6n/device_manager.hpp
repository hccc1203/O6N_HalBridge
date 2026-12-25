#pragma once

#include "device/idevice.hpp"
#include "o6n/config.hpp"
#include <map>
#include <memory>
#include <string>

namespace o6n {

class BusManager;

class DeviceManager {
public:
    void add(std::string id, std::string bus_id, std::unique_ptr<IDevice> driver);
    void add(const DeviceConfig& config, const BusManager& buses);
    bool initialize_all(const BusManager& buses);
    bool close_all() noexcept;
private:
    friend class RobotHal;
    struct Entry {
        std::string bus_id;
        std::unique_ptr<IDevice> driver;
        bool initialized = false;
        bool stopped = false;
        bool stop_ok = true;
        void stop() noexcept;
    };
    std::map<std::string, Entry> devices_;
};

} // namespace o6n
