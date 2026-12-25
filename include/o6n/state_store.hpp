#pragma once

#include "o6n/types.hpp"
#include <map>
#include <mutex>
#include <optional>
#include <string>

namespace o6n {

struct Sample {
    Bytes data;
    Clock::time_point time;
};

class StateStore {
public:
    std::optional<Sample> get(const std::string& id) const;
    bool fresh(Period max_age) const;
private:
    friend class RobotHal;
    // 每台设备单独加锁。读这台电机的反馈时，其他设备还能更新自己的数据。
    struct Slot {
        mutable std::mutex mutex;
        std::optional<Sample> value;
    };
    std::map<std::string, Slot> slots_;
    void put(const std::string& id, Bytes data);
};

} // namespace o6n
