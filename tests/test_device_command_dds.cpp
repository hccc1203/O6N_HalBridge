#include "o6n/dds/device_command_reader.hpp"
#include "DeviceCommand.h"

#include <chrono>
#include <cstdlib>
#include <mutex>
#include <optional>
#include <thread>

using namespace o6n;
using namespace std::chrono_literals;

static void check(bool condition) {
    if (!condition) std::abort();
}

int main() {
    std::mutex mutex;
    std::optional<DeviceCommand> received;
    DeviceCommandReader reader([&](const DeviceCommand& command) {
        std::lock_guard lock(mutex);
        received = command;
    });

    auto participant = dds_create_participant(DDS_DOMAIN_DEFAULT, nullptr, nullptr);
    check(participant >= 0);
    auto topic = dds_create_topic(participant, &MotionControl_DeviceCommand_desc,
                                  device_command_topic, nullptr, nullptr);
    check(topic >= 0);
    dds_qos_t* qos = dds_create_qos();
    check(qos != nullptr);
    dds_qset_reliability(qos, DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_durability(qos, DDS_DURABILITY_VOLATILE);
    auto writer = dds_create_writer(participant, topic, qos, nullptr);
    dds_delete_qos(qos);
    check(writer >= 0);

    // 等发布端和订阅端匹配上，否则 BEST_EFFORT 的第一条可能丢。
    {
        auto deadline = std::chrono::steady_clock::now() + 2s;
        bool matched = false;
        dds_publication_matched_status_t status{};
        while (std::chrono::steady_clock::now() < deadline) {
            if (dds_get_publication_matched_status(writer, &status) >= 0 && status.current_count >= 1) {
                matched = true;
                break;
            }
            std::this_thread::sleep_for(5ms);
        }
        check(matched);
    }

    MotionControl_DeviceCommand sample{};
    sample.command_sequence = 42;
    sample.servo_position[0] = 100;
    sample.servo_position[1] = 200;
    sample.servo_position[2] = 300;
    sample.screen_index = 1;
    sample.screen_pattern = 6;
    sample.motor_position_rad = 1.5f;
    check(dds_write(writer, &sample) >= 0);

    {
        auto deadline = std::chrono::steady_clock::now() + 2s;
        while (std::chrono::steady_clock::now() < deadline) {
            { std::lock_guard lock(mutex); if (received) break; }
            std::this_thread::sleep_for(5ms);
        }
        std::lock_guard lock(mutex);
        check(received.has_value());
        check(received->sequence == 42);
        check(received->servo_position[0] == 100);
        check(received->servo_position[1] == 200);
        check(received->servo_position[2] == 300);
        check(received->screen_index == 1);
        check(received->screen_pattern == 6);
        check(received->motor_position_rad == 1.5f);
    }

    // 非法命令（tick 超 4095）应被 convert 丢弃，不回调。
    {
        std::lock_guard lock(mutex);
        received.reset();
    }
    sample.servo_position[0] = 5000;
    check(dds_write(writer, &sample) >= 0);
    std::this_thread::sleep_for(300ms);
    {
        std::lock_guard lock(mutex);
        check(!received.has_value());
    }

    dds_delete(writer);
    dds_delete(topic);
    dds_delete(participant);
    return 0;
}
