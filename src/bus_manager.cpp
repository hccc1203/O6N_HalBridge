#include "o6n/bus_manager.hpp"
#include "bus/uart3_bus.hpp"
#include "bus/usb1_bus.hpp"
#include <spdlog/spdlog.h>
#include <stdexcept>
#include <utility>

namespace o6n {

void BusManager::add(const BusConfig& config) {
    using Factory = std::unique_ptr<IBus> (*)(const BusConfig&);
    static const std::map<std::string, Factory> drivers{
        {"usb1", [](const BusConfig& bus) -> std::unique_ptr<IBus> {
            return std::make_unique<USB1_Bus>(bus.address);
        }},
        {"uart3", [](const BusConfig& bus) -> std::unique_ptr<IBus> {
            return std::make_unique<UART3Bus>(bus.address);
        }}
    };
    auto driver = drivers.find(config.type);
    if (driver == drivers.end()) throw std::invalid_argument("unknown bus type: " + config.type);
    if (config.frequency_hz <= 0 || config.frequency_hz > 1000000)
        throw std::invalid_argument("invalid bus frequency: " + config.name);
    add(config.name, driver->second(config), std::chrono::nanoseconds{1000000000} / config.frequency_hz);
    spdlog::info("Registered bus {} type={} address={} frequency={}Hz",
                 config.name, config.type, config.address, config.frequency_hz);
}

void BusManager::add(std::string id, std::unique_ptr<IBus> bus, Clock::duration period) {
    if (id.empty() || !bus || period <= Clock::duration::zero() ||
        !buses_.try_emplace(id, Entry{std::move(bus), period}).second)
        throw std::invalid_argument("invalid or duplicate bus: " + id);
}

IBus* BusManager::find(const std::string& id) const {
    auto it = buses_.find(id);
    return it == buses_.end() ? nullptr : it->second.driver.get();
}

bool BusManager::open_all() {
    for (auto& [id, bus] : buses_) {
        if (bus.opened) continue;
        // 先把这条总线记进清理范围。即使 open() 中途失败，也能收回已申请的资源。
        bus.opened = true;
        if (!bus.driver->open()) {
            spdlog::error("Bus {} open failed", id);
            close_all();
            return false;
        }
        spdlog::info("Bus {} opened", id);
    }
    return true;
}

void BusManager::close_all() noexcept {
    for (auto& [id, bus] : buses_) {
        if (bus.opened) bus.driver->close();
        bus.opened = false;
    }
}

} // namespace o6n
