#pragma once

#include "o6n/state_store.hpp"
#include <map>
#include <mutex>
#include <optional>
#include <string>

namespace o6n {

// 命令仓库：DDS 回调线程写入，ControlLoop 读取。命令低频，一把锁就够。
// 覆盖语义：每台设备只保留最新一条，新命令会顶掉还没被取走的旧命令。
class CommandStore {
public:
    // 覆盖式写入，并用本地时钟打时间戳（发布端和 HAL 的单调时钟不共享）。
    void put(std::string id, Bytes data);
    // 整批取走并清空，交给 ControlLoop 慢慢检查，写入方不必等检查做完。
    std::map<std::string, Sample> take();
    std::optional<Sample> get(const std::string& id) const;
    void clear();
private:
    mutable std::mutex mutex_;
    std::map<std::string, Sample> latest_;
};

} // namespace o6n
