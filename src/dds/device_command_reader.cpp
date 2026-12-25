#include "o6n/dds/device_command_reader.hpp"
#include "DeviceCommand.h"

#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>

namespace o6n {
namespace {

dds_entity_t checked(dds_entity_t result, const char* operation) {
    if (result < 0) throw std::runtime_error(std::string(operation) + ": " + dds_strretcode(result));
    return result;
}

// 只收合法的命令：舵机 tick 不超过 4095，屏号/图案在范围内，电机位置得是有限值。
std::optional<DeviceCommand> convert(const MotionControl_DeviceCommand& sample) {
    DeviceCommand cmd{};
    cmd.sequence = sample.command_sequence;
    for (std::size_t i = 0; i < cmd.servo_position.size(); ++i) {
        if (sample.servo_position[i] > 4095) return std::nullopt;
        cmd.servo_position[i] = sample.servo_position[i];
    }
    if (sample.screen_index > 1 || sample.screen_pattern > 6) return std::nullopt;
    cmd.screen_index = sample.screen_index;
    cmd.screen_pattern = sample.screen_pattern;
    if (!std::isfinite(sample.motor_position_rad)) return std::nullopt;
    cmd.motor_position_rad = sample.motor_position_rad;
    return cmd;
}

} // namespace

DeviceCommandReader::DeviceCommandReader(Handler handler, dds_domainid_t domain)
    : handler_(std::move(handler)) {
    if (!handler_) throw std::invalid_argument("missing device command handler");
    participant_ = checked(dds_create_participant(domain, nullptr, nullptr), "DDS participant");
    try {
        auto topic = checked(dds_create_topic(participant_, &MotionControl_DeviceCommand_desc,
                                              device_command_topic, nullptr, nullptr),
                             "DeviceCommand topic");
        std::unique_ptr<dds_qos_t, decltype(&dds_delete_qos)> qos(dds_create_qos(), dds_delete_qos);
        std::unique_ptr<dds_listener_t, decltype(&dds_delete_listener)> listener(
            dds_create_listener(this), dds_delete_listener);
        if (!qos || !listener) throw std::bad_alloc();
        // 覆盖语义：只要最新一条，尽力而为不阻塞发布端。
        dds_qset_reliability(qos.get(), DDS_RELIABILITY_BEST_EFFORT, 0);
        dds_qset_history(qos.get(), DDS_HISTORY_KEEP_LAST, 1);
        dds_qset_durability(qos.get(), DDS_DURABILITY_VOLATILE);
        dds_lset_data_available(listener.get(), on_data);
        checked(dds_create_reader(participant_, topic, qos.get(), listener.get()), "DeviceCommand reader");
    } catch (...) {
        dds_delete(participant_);
        throw;
    }
}

DeviceCommandReader::~DeviceCommandReader() { dds_delete(participant_); }

void DeviceCommandReader::on_data(dds_entity_t reader, void* context) {
    MotionControl_DeviceCommand sample{};
    void* buffer = &sample;
    dds_sample_info_t info{};
    if (dds_take(reader, &buffer, &info, 1, 1) == 1 && info.valid_data) {
        if (auto cmd = convert(sample)) static_cast<DeviceCommandReader*>(context)->handler_(*cmd);
    }
}

} // namespace o6n
