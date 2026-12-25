#include "o6n/command_store.hpp"
#include <utility>

namespace o6n {

void CommandStore::put(std::string id, Bytes data) {
    std::lock_guard lock(mutex_);
    latest_.insert_or_assign(std::move(id), Sample{std::move(data), Clock::now()});
}

std::map<std::string, Sample> CommandStore::take() {
    std::lock_guard lock(mutex_);
    std::map<std::string, Sample> result;
    result.swap(latest_);
    return result;
}

std::optional<Sample> CommandStore::get(const std::string& id) const {
    std::lock_guard lock(mutex_);
    auto it = latest_.find(id);
    return it == latest_.end() ? std::optional<Sample>{} : it->second;
}

void CommandStore::clear() {
    std::lock_guard lock(mutex_);
    latest_.clear();
}

} // namespace o6n
