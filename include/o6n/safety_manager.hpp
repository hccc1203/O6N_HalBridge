#pragma once

#include "o6n/state_store.hpp"
#include <atomic>
#include <shared_mutex>

namespace o6n {

enum class SafetyMode { inhibited, ready, running, fault };

struct Timing {
    Period control_period, monitor_period, feedback_timeout, command_timeout;
};

class SafetyManager {
public:
    SafetyManager(const StateStore& states, Timing timing);
    SafetyMode mode() const noexcept { return mode_.load(); }
private:
    friend class RobotHal;
    const StateStore& states_;
    Timing timing_;
    mutable std::shared_mutex gate_;
    std::atomic<SafetyMode> mode_{SafetyMode::inhibited};
    void set(SafetyMode mode);
    bool transition(SafetyMode from, SafetyMode to);
    bool feedback_ok() const;
    bool command_ok(const Sample& command) const;
};

} // namespace o6n
