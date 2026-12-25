#include "o6n/safety_manager.hpp"
#include <mutex>
#include <stdexcept>

namespace o6n {

SafetyManager::SafetyManager(const StateStore& states, Timing timing)
    : states_(states), timing_(timing) {
    if (timing.control_period.count() <= 0 || timing.monitor_period.count() <= 0 ||
        timing.feedback_timeout.count() <= 0 || timing.command_timeout.count() <= 0)
        throw std::invalid_argument("HAL periods and timeouts must be positive");
}

void SafetyManager::set(SafetyMode mode) {
    std::unique_lock lock(gate_);
    mode_ = mode;
}

bool SafetyManager::transition(SafetyMode from, SafetyMode to) {
    std::unique_lock lock(gate_);
    if (mode_ != from || !feedback_ok()) return false;
    mode_ = to;
    return true;
}

bool SafetyManager::feedback_ok() const { return states_.fresh(timing_.feedback_timeout); }

bool SafetyManager::command_ok(const Sample& command) const {
    return Clock::now() - command.time <= timing_.command_timeout;
}

} // namespace o6n
