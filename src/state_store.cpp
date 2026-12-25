#include "o6n/state_store.hpp"
#include <utility>

namespace o6n {

std::optional<Sample> StateStore::get(const std::string& id) const {
    auto it = slots_.find(id);
    if (it == slots_.end()) return {};
    std::lock_guard lock(it->second.mutex);
    return it->second.value;
}

void StateStore::put(const std::string& id, Bytes data) {
    auto& slot = slots_.at(id);
    std::lock_guard lock(slot.mutex);
    slot.value = Sample{std::move(data), Clock::now()};
}

bool StateStore::fresh(Period max_age) const {
    // 每台设备都得有近期反馈。只要有一台还没报到，或上次反馈太久，就不能放行。
    for (const auto& [id, slot] : slots_) {
        std::lock_guard lock(slot.mutex);
        if (!slot.value || Clock::now() - slot.value->time > max_age) return false;
    }
    return !slots_.empty();
}

} // namespace o6n
