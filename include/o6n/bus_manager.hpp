#pragma once

#include "bus/ibus.hpp"
#include "o6n/config.hpp"
#include <map>
#include <memory>
#include <string>

namespace o6n {

class BusManager {
public:
    void add(std::string id, std::unique_ptr<IBus> bus, Clock::duration period);
    void add(const BusConfig& config);
    IBus* find(const std::string& id) const;
    bool open_all();
    void close_all() noexcept;
private:
    friend class RobotHal;
    struct Entry {
        std::unique_ptr<IBus> driver;
        Clock::duration period;
        bool opened = false;
    };
    std::map<std::string, Entry> buses_;
};

} // namespace o6n
