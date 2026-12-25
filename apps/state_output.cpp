#include "state_output.hpp"
#include "device/ft2915.hpp"
#include "device/eyes_led.hpp"
#include "device/radxa_imu.hpp"
#include <spdlog/spdlog.h>

namespace o6n {
void print_states(const RobotHal& hal, const Config& config) {
    for (const auto& device : config.devices) {
        const auto sample = hal.state(device.name);
        if (!sample) continue;
        auto age = std::chrono::duration_cast<Period>(Clock::now() - sample->time).count();
        if (device.type == "ft2915") {
            ServoState state{};
            if (!decode_servo_state(sample->data, state)) continue;
            for (const auto& servo : state)
                spdlog::info("{} id={} position_tick={} speed_raw={} age_ms={}",
                             device.name, servo.id, servo.position, servo.speed, age);
        } else if (device.type == "radxa_imu") {
            ImuState state{};
            if (!decode_imu_state(sample->data, state)) continue;
            spdlog::info("{} valid={} status=0x{:02x} counter={} gyro_deg_s=[{:.4f},{:.4f},{:.4f}] quat_wxyz=[{:.4f},{:.4f},{:.4f},{:.4f}] age_ms={}",
                device.name, state.valid, state.status, state.counter,
                state.gyro_deg_s[0], state.gyro_deg_s[1], state.gyro_deg_s[2],
                state.quaternion_wxyz[0], state.quaternion_wxyz[1], state.quaternion_wxyz[2], state.quaternion_wxyz[3], age);
        } else if (device.type == "eyes_led" && sample->data.size() == 2) {
            spdlog::info("{} left={} right={} age_ms={}", device.name,
                         EyesLed::mode_name(sample->data[0]), EyesLed::mode_name(sample->data[1]), age);
        } else {
            spdlog::info("{} state_bytes={} age_ms={}", device.name, sample->data.size(), age);
        }
    }
}
}
