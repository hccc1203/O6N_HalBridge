#pragma once

#include "bus/uart3_bus.hpp"
#include "device/idevice.hpp"
#include <array>

namespace o6n {

struct ServoFeedback {
    int id, position, speed;
};
using ServoState = std::array<ServoFeedback, 3>;
// 按构造时的 ID 顺序给三个单圈目标，单位是 tick。
using ServoCommand = std::array<std::uint16_t, 3>;
Bytes encode_servo_command(const ServoCommand& targets);
bool decode_servo_state(const Bytes& data, ServoState& out) noexcept;

class FT2915 final : public IDevice {
public:
    enum class Access { control, read_only };
    explicit FT2915(std::array<int, 3> ids, Access access = Access::control);
    bool initialize(IBus& bus) noexcept override;
    bool read(Bytes& decoded_state) override;
    bool accepts(const Bytes& command) const noexcept override;
    bool write(const Bytes& command) noexcept override;
    bool safe_stop() noexcept override;
    void close() noexcept override { bus_ = nullptr; }
private:
    std::array<int, 3> ids_;
    Access access_;
    UART3Bus* bus_ = nullptr;
    bool read_group(ServoState& state);
    bool write_group(const ServoCommand& targets);
};

} // namespace o6n
