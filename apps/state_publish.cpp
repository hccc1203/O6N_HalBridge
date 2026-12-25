#include "state_publish.hpp"
#include "device/ft2915.hpp"
#include "device/radxa_imu.hpp"

#include <limits>
#include <string_view>

namespace o6n {
namespace {

// 按设备类型找名字，避免写死 servos/imu/EyesLed。
const std::string* find_device(const Config& config, std::string_view type) {
    for (const auto& device : config.devices)
        if (device.type == type) return &device.name;
    return nullptr;
}

} // namespace

void fill_robot_state(const RobotHal& hal, const Config& config, RobotStateSample& msg) {
    msg.safety_mode = static_cast<std::uint8_t>(hal.mode());

    // 舵机：decode_servo_state 解开 3×[id, 位置 tick, 速度]。
    if (const auto* servo = find_device(config, "ft2915")) {
        if (const auto sample = hal.state(*servo)) {
            ServoState state{};
            if (decode_servo_state(sample->data, state)) {
                for (std::size_t i = 0; i < state.size(); ++i) {
                    msg.servo[i].id = static_cast<std::uint8_t>(state[i].id);
                    msg.servo[i].position = static_cast<std::uint16_t>(state[i].position);
                    msg.servo[i].speed = static_cast<std::int16_t>(state[i].speed);
                }
            }
        }
    }

    // IMU：decode_imu_state 解开角速度/四元数/状态。
    if (const auto* imu = find_device(config, "radxa_imu")) {
        if (const auto sample = hal.state(*imu)) {
            ImuState state{};
            if (decode_imu_state(sample->data, state)) {
                msg.imu.gyro_deg_s = state.gyro_deg_s;
                msg.imu.quaternion_wxyz = state.quaternion_wxyz;
                msg.imu.counter = state.counter;
                msg.imu.status = state.status;
                msg.imu.valid = state.valid ? 1 : 0;
            }
        }
    }

    // 眼睛：直接读左右屏两个字节，255=未知。
    if (const auto* eyes = find_device(config, "eyes_led")) {
        if (const auto sample = hal.state(*eyes); sample && sample->data.size() == 2) {
            msg.eyes.left_mode = sample->data[0];
            msg.eyes.right_mode = sample->data[1];
        }
    }

    // 电机预留：暂无设备，发 NaN 占位。
    msg.motor_position_rad.fill(std::numeric_limits<float>::quiet_NaN());
    msg.motor_velocity_rad_s.fill(std::numeric_limits<float>::quiet_NaN());
}
} // namespace o6n
