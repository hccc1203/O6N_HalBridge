#include "device/ft2915.hpp"
#include "register_word.hpp"

#include <algorithm>
#include <stdexcept>

namespace o6n {
namespace {
constexpr int goal_register = 42;
constexpr int position_register = 56;
constexpr int max_position = 4095;
}

FT2915::FT2915(std::array<int, 3> ids, Access access) : ids_(ids), access_(access) {
    for (auto id : ids_) {
        if (id < 0 || id > 253 || id == 200 || std::count(ids_.begin(), ids_.end(), id) != 1)
            throw std::invalid_argument("expected three distinct servo IDs in 0..253 excluding IMU ID 200");
    }
}

Bytes encode_servo_command(const ServoCommand& targets) {
    Bytes data;
    for (auto target : targets) append_word(data, target);
    return data;
}

bool decode_servo_state(const Bytes& data, ServoState& out) noexcept {
    if (data.size() != out.size() * 5) return false;
    for (std::size_t i = 0; i < out.size(); ++i) {
        auto speed = read_word(data, i * 5 + 3);
        out[i] = {data[i * 5], read_word(data, i * 5 + 1), speed >= 32768 ? speed - 65536 : speed};
    }
    return true;
}

bool FT2915::initialize(IBus& bus) noexcept {
    bus_ = dynamic_cast<UART3Bus*>(&bus);
    ServoState state{};
    try {
        return bus_ && read_group(state);
    } catch (...) {
        return false;
    }
}

bool FT2915::read_group(ServoState& state) {
    if (!bus_) return false;
    Bytes data;
    for (std::size_t i = 0; i < ids_.size(); ++i) {
        if (!bus_->read_registers(ids_[i], position_register, 4, data)) return false;
        int speed = read_word(data, 2);
        // 舵机用最高位表示方向，其余 15 位是速度大小。
        state[i] = {ids_[i], read_word(data, 0), (speed & 0x8000) ? -(speed & 0x7fff) : speed};
    }
    return true;
}

bool FT2915::read(Bytes& decoded_state) {
    ServoState state{};
    if (!read_group(state)) return false;
    Bytes data;
    for (const auto& servo : state) {
        data.push_back(std::uint8_t(servo.id));
        append_word(data, servo.position);
        append_word(data, std::uint16_t(servo.speed));
    }
    decoded_state.swap(data);
    return true;
}

bool FT2915::accepts(const Bytes& command) const noexcept {
    if (access_ == Access::read_only || command.size() != ids_.size() * 2) return false;
    for (std::size_t i = 0; i < command.size(); i += 2) {
        if (read_word(command, i) > max_position) return false;
    }
    return true;
}

bool FT2915::write_group(const ServoCommand& targets) {
    if (!bus_) return false;
    std::vector<UART3Bus::Entry> entries;
    for (std::size_t i = 0; i < ids_.size(); ++i) {
        if (targets[i] > max_position) return false;
        entries.push_back({std::uint8_t(ids_[i]), {}});
        append_word(entries.back().data, targets[i]);
    }
    if (!bus_->sync_write(goal_register, 2, entries)) return false;
    Bytes reply;
    for (std::size_t i = 0; i < ids_.size(); ++i) {
        if (!bus_->read_registers(ids_[i], goal_register, 2, reply) ||
            read_word(reply, 0) != targets[i]) return false;
    }
    return true;
}

bool FT2915::write(const Bytes& command) noexcept {
    if (!accepts(command)) return false;
    try {
        return write_group({read_word(command, 0), read_word(command, 2), read_word(command, 4)});
    } catch (...) {
        return false;
    }
}

bool FT2915::safe_stop() noexcept {
    // 采集程序从未接管运动，退出时也不用改舵机的目标位置。
    if (access_ == Access::read_only) return true;
    try {
        ServoState state{};
        if (!read_group(state)) return false;
        ServoCommand targets{};
        for (std::size_t i = 0; i < state.size(); ++i) targets[i] = state[i].position;
        return write_group(targets);
    } catch (...) {
        return false;
    }
}
} // namespace o6n
