#pragma once

#include <array>
#include <cstdint>
#include <dds/dds.h>
#include <functional>

namespace o6n {

inline constexpr char device_command_topic[] = "/MotionControl/DeviceCommand";

// 一条命令的内容，与 DDS 解耦。上层把它拆成各设备的命令再写入 CommandStore。
struct DeviceCommand {
    std::uint64_t sequence;
    std::array<std::uint16_t, 3> servo_position; // 原始 tick 0..4095
    std::uint8_t screen_index;                   // 0 或 1
    std::uint8_t screen_pattern;                 // 0..6
    float motor_position_rad;                    // 弧度，暂无消费者
};

// 订阅 /MotionControl/DeviceCommand。回调在 Cyclone 内部的 listener 线程上执行。
class DeviceCommandReader {
public:
    using Handler = std::function<void(const DeviceCommand&)>;
    explicit DeviceCommandReader(Handler handler, dds_domainid_t domain = DDS_DOMAIN_DEFAULT);
    ~DeviceCommandReader();
    DeviceCommandReader(const DeviceCommandReader&) = delete;
    DeviceCommandReader& operator=(const DeviceCommandReader&) = delete;
private:
    static void on_data(dds_entity_t reader, void* context);
    Handler handler_;
    dds_entity_t participant_;
};

} // namespace o6n
