#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <dds/dds.h>
#include <functional>
#include <thread>

namespace o6n {

inline constexpr char robot_state_topic[] = "/RobotState";

// 一条机器人状态的普通结构，与 DDS 解耦。hal_bridge 填好后交给 publisher。
struct ServoSample {
    std::uint8_t id = 0;
    std::uint16_t position = 0; // 位置 tick，0..4095
    std::int16_t speed = 0;     // 速度（有符号）
};
struct ImuSample {
    std::array<double, 3> gyro_deg_s{};
    std::array<double, 4> quaternion_wxyz{}; // 四元数，无效时为 NaN
    std::uint8_t counter = 0, status = 0, valid = 0;
};
struct EyesSample {
    std::uint8_t left_mode = 255, right_mode = 255; // 图案索引 0..6，255=未知
};
struct RobotStateSample {
    std::array<ServoSample, 3> servo{};
    ImuSample imu{};
    EyesSample eyes{};
    std::uint8_t safety_mode = 0; // 0=inhibited 1=ready 2=running 3=fault
    // 电机预留，暂无设备，填 NaN。
    std::array<float, 10> motor_position_rad{};
    std::array<float, 10> motor_velocity_rad_s{};
};

// 以固定周期把机器人状态发布到 /RobotState。自带后台线程，每轮调 fill 填状态再写 DDS。
class RobotStatePublisher {
public:
    explicit RobotStatePublisher(dds_domainid_t domain = DDS_DOMAIN_DEFAULT);
    ~RobotStatePublisher();
    RobotStatePublisher(const RobotStatePublisher&) = delete;
    RobotStatePublisher& operator=(const RobotStatePublisher&) = delete;
    // sequence 由 publisher 自增，fill 不用管。
    void start(std::function<void(RobotStateSample&)> fill,
               std::chrono::nanoseconds period = std::chrono::milliseconds(5));
    void stop() noexcept;
private:
    void publish_loop();
    std::function<void(RobotStateSample&)> fill_;
    std::chrono::nanoseconds period_{std::chrono::milliseconds(5)};
    std::uint64_t sequence_ = 0;
    dds_entity_t participant_ = 0, topic_ = 0, writer_ = 0;
    std::thread thread_;
    std::atomic<bool> running_{false};
};

} // namespace o6n
