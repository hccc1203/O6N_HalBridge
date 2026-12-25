#pragma once

#include "o6n/dds/robot_state_publisher.hpp"
#include "o6n/robot_hal.hpp"

namespace o6n {
// 从 StateStore 读各设备最新状态，解码后填进 RobotStateSample（不含 sequence）。
void fill_robot_state(const RobotHal& hal, const Config& config, RobotStateSample& msg);
} // namespace o6n
