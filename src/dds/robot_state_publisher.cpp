#include "o6n/dds/robot_state_publisher.hpp"
#include "RobotState.h"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

namespace o6n {
namespace {

dds_entity_t checked(dds_entity_t result, const char* operation) {
    if (result < 0) throw std::runtime_error(std::string(operation) + ": " + dds_strretcode(result));
    return result;
}

// 把 hal 侧的普通结构拷进 DDS 生成结构。sequence 由调用方先填。
void convert(const RobotStateSample& in, Telemetry_RobotState& out) {
    out.safety_mode = in.safety_mode;
    for (std::size_t i = 0; i < in.servo.size(); ++i) {
        out.servo[i].id = in.servo[i].id;
        out.servo[i].position = in.servo[i].position;
        out.servo[i].speed = in.servo[i].speed;
    }
    for (std::size_t i = 0; i < 3; ++i) out.imu.gyro_deg_s[i] = in.imu.gyro_deg_s[i];
    for (std::size_t i = 0; i < 4; ++i) out.imu.quaternion_wxyz[i] = in.imu.quaternion_wxyz[i];
    out.imu.counter = in.imu.counter;
    out.imu.status = in.imu.status;
    out.imu.valid = in.imu.valid;
    out.eyes.left_mode = in.eyes.left_mode;
    out.eyes.right_mode = in.eyes.right_mode;
    for (std::size_t i = 0; i < in.motor_position_rad.size(); ++i) {
        out.motor_position_rad[i] = in.motor_position_rad[i];
        out.motor_velocity_rad_s[i] = in.motor_velocity_rad_s[i];
    }
}

} // namespace

RobotStatePublisher::RobotStatePublisher(dds_domainid_t domain) {
    participant_ = checked(dds_create_participant(domain, nullptr, nullptr), "DDS participant");
    try {
        topic_ = checked(dds_create_topic(participant_, &Telemetry_RobotState_desc,
                                          robot_state_topic, nullptr, nullptr),
                         "RobotState topic");
        std::unique_ptr<dds_qos_t, decltype(&dds_delete_qos)> qos(dds_create_qos(), dds_delete_qos);
        if (!qos) throw std::bad_alloc();
        // 覆盖语义：只要最新一条，尽力而为不阻塞订阅端。
        dds_qset_reliability(qos.get(), DDS_RELIABILITY_BEST_EFFORT, 0);
        dds_qset_history(qos.get(), DDS_HISTORY_KEEP_LAST, 1);
        dds_qset_durability(qos.get(), DDS_DURABILITY_VOLATILE);
        writer_ = checked(dds_create_writer(participant_, topic_, qos.get(), nullptr),
                          "RobotState writer");
    } catch (...) {
        dds_delete(participant_); // 连同 topic_/writer_ 一起回收。
        throw;
    }
}

RobotStatePublisher::~RobotStatePublisher() {
    stop();
    dds_delete(participant_);
}

void RobotStatePublisher::start(std::function<void(RobotStateSample&)> fill,
                                std::chrono::nanoseconds period) {
    if (running_) throw std::logic_error("publisher already running");
    if (!fill) throw std::invalid_argument("missing state fill callback");
    fill_ = std::move(fill);
    period_ = period;
    running_ = true;
    thread_ = std::thread(&RobotStatePublisher::publish_loop, this);
}

void RobotStatePublisher::stop() noexcept {
    if (!running_) return;
    running_ = false;
    if (thread_.joinable()) thread_.join();
}

void RobotStatePublisher::publish_loop() {
    auto next = std::chrono::steady_clock::now();
    while (running_) {
        RobotStateSample sample{};
        fill_(sample);
        Telemetry_RobotState message{};
        message.sequence_number = sequence_++;
        convert(sample, message);
        if (dds_write(writer_, &message) < 0) {
            // 尽力而为：写失败不退出线程，下一轮再试。
        }
        next += period_;
        // 一轮耗时超过周期时跳过已错过的时刻，避免连续追帧。
        if (next <= std::chrono::steady_clock::now())
            next = std::chrono::steady_clock::now() + period_;
        std::this_thread::sleep_until(next);
    }
}

} // namespace o6n
