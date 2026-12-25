#include "o6n/dds/device_command_reader.hpp"
#include "o6n/robot_hal.hpp"
#include "device/ft2915.hpp"
#include "DeviceCommand.h"

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <thread>

using namespace o6n;
using namespace std::chrono_literals;

static void check(bool condition) {
    if (!condition) std::abort();
}

// 不接真硬件，用 mock 设备验证「DDS 命令 → submit → control_loop → io 线程 → device->write」整条链。
struct Bus final : IBus {
    bool open() noexcept override { opened = true; return true; }
    void close() noexcept override { opened = false; }
    bool opened = false;
};

struct Device final : IDevice {
    bool initialize(IBus&) noexcept override { return true; }
    bool read(Bytes& state) override { state = {0}; return true; }
    bool accepts(const Bytes& command) const noexcept override { return command.size() == 6; }
    bool write(const Bytes& command) noexcept override {
        written = command; // 先写数据，再置 count，主线程看到 count 后读 written 是安全的。
        count.fetch_add(1, std::memory_order_release);
        return true;
    }
    bool safe_stop() noexcept override { return true; }
    void close() noexcept override {}
    std::atomic<int> count{0};
    Bytes written;
};

int main() {
    RobotHal hal({5ms, 10ms, 500ms, 500ms});
    hal.add_bus("uart3", std::make_unique<Bus>(), 1ms);
    auto device = std::make_unique<Device>();
    auto* driver = device.get();
    hal.add_device("servo", "uart3", std::move(device));
    check(hal.start());
    check(hal.permit_run());

    DeviceCommandReader reader([&hal](const DeviceCommand& command) {
        check(hal.submit("servo", encode_servo_command(
            {command.servo_position[0], command.servo_position[1], command.servo_position[2]})));
    });

    auto participant = dds_create_participant(DDS_DOMAIN_DEFAULT, nullptr, nullptr);
    check(participant >= 0);
    auto topic = dds_create_topic(participant, &MotionControl_DeviceCommand_desc,
                                  device_command_topic, nullptr, nullptr);
    check(topic >= 0);
    dds_qos_t* qos = dds_create_qos();
    dds_qset_reliability(qos, DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_durability(qos, DDS_DURABILITY_VOLATILE);
    auto writer = dds_create_writer(participant, topic, qos, nullptr);
    dds_delete_qos(qos);
    check(writer >= 0);

    {
        bool matched = false;
        dds_publication_matched_status_t status{};
        auto deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < deadline && !matched) {
            matched = dds_get_publication_matched_status(writer, &status) >= 0 && status.current_count >= 1;
            if (!matched) std::this_thread::sleep_for(5ms);
        }
        check(matched);
    }

    MotionControl_DeviceCommand sample{};
    sample.servo_position[0] = 100;
    sample.servo_position[1] = 200;
    sample.servo_position[2] = 300;
    check(dds_write(writer, &sample) >= 0);

    const auto expected = encode_servo_command({100, 200, 300});
    auto deadline = std::chrono::steady_clock::now() + 2s;
    while (driver->count.load(std::memory_order_acquire) == 0 && std::chrono::steady_clock::now() < deadline)
        std::this_thread::sleep_for(1ms);
    check(driver->count.load(std::memory_order_acquire) == 1);
    check(driver->written == expected);

    dds_delete(writer);
    dds_delete(topic);
    dds_delete(participant);
    check(hal.stop());
    return 0;
}
