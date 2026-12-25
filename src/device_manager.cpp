#include "o6n/device_manager.hpp"
#include "o6n/bus_manager.hpp"
#include "device/ft2915.hpp"
#include "device/eyes_led.hpp"
#include "device/radxa_imu.hpp"
#include <spdlog/spdlog.h>
#include <stdexcept>
#include <utility>

namespace o6n {

void DeviceManager::add(const DeviceConfig& config, const BusManager& buses) {
    using Factory = std::unique_ptr<IDevice> (*)(const DeviceConfig&, IBus*);
    // 新设备类型在这里登记，外层只遍历配置。
    static const std::map<std::string, Factory> drivers{
        {"eyes_led", [](const DeviceConfig& device, IBus* bus) -> std::unique_ptr<IDevice> {
            if (!dynamic_cast<USB1_Bus*>(bus) || device.addresses != std::vector<int>{0, 1})
                throw std::invalid_argument("eyes_led requires USB1 and screens [0, 1]: " + device.name);
            return std::make_unique<EyesLed>(device.read_only);
        }},
        {"ft2915", [](const DeviceConfig& device, IBus* bus) -> std::unique_ptr<IDevice> {
            if (!dynamic_cast<UART3Bus*>(bus) || device.addresses.size() != 3)
                throw std::invalid_argument("ft2915 requires UART3 and three IDs: " + device.name);
            return std::make_unique<FT2915>(
                std::array<int, 3>{device.addresses[0], device.addresses[1], device.addresses[2]},
                device.read_only ? FT2915::Access::read_only : FT2915::Access::control);
        }},
        {"radxa_imu", [](const DeviceConfig& device, IBus* bus) -> std::unique_ptr<IDevice> {
            if (!dynamic_cast<UART3Bus*>(bus) || device.addresses != std::vector<int>{200})
                throw std::invalid_argument("radxa_imu requires UART3 and ID 200: " + device.name);
            return std::make_unique<RadxaImu>();
        }}
    };
    auto driver = drivers.find(config.type);
    if (driver == drivers.end()) throw std::invalid_argument("unknown device type: " + config.type);
    add(config.name, config.bus, driver->second(config, buses.find(config.bus)));
    spdlog::info("Registered device {} type={} bus={}", config.name, config.type, config.bus);
}

void DeviceManager::add(std::string id, std::string bus_id, std::unique_ptr<IDevice> driver) {
    if (id.empty() || bus_id.empty() || !driver ||
        !devices_.try_emplace(id, Entry{std::move(bus_id), std::move(driver)}).second)
        throw std::invalid_argument("invalid or duplicate device: " + id);
}

bool DeviceManager::initialize_all(const BusManager& buses) {
    for (auto& [id, device] : devices_) {
        if (device.initialized) continue;
        auto* bus = buses.find(device.bus_id);
        if (!bus) return false;
        device.initialized = true;
        device.stopped = false;
        device.stop_ok = true;
        if (!device.driver->initialize(*bus)) {
            spdlog::error("Device {} self-check failed on {}", id, device.bus_id);
            return false;
        }
        spdlog::info("Device {} self-check passed", id);
    }
    return !devices_.empty();
}

void DeviceManager::Entry::stop() noexcept {
    // IO 线程退出时可能已经停过设备。清理时沿用上次的结果，避免重复发送安全指令。
    if (!stopped) stop_ok = driver->safe_stop();
    stopped = true;
}

bool DeviceManager::close_all() noexcept {
    bool ok = true;
    for (auto& [id, device] : devices_) {
        if (!device.initialized) continue;
        device.stop();
        ok = ok && device.stop_ok;
        device.driver->close();
        device.initialized = false;
    }
    return ok;
}

} // namespace o6n
