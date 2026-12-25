#include "device/radxa_imu.hpp"
#include "register_word.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace o6n {
namespace {
constexpr int imu_id = 200;
// HAL 内部保存 7 个小端 binary64，后面跟计数、状态和姿态有效位。
constexpr std::size_t state_size = 7 * 8 + 3;
static_assert(sizeof(double) == 8 && std::numeric_limits<double>::is_iec559);

void append_double(Bytes& data, double value) {
    std::uint64_t bits;
    std::memcpy(&bits, &value, sizeof bits);
    for (unsigned shift = 0; shift < 64; shift += 8) data.push_back(std::uint8_t(bits >> shift));
}

double read_double(const Bytes& data, std::size_t offset) noexcept {
    std::uint64_t bits = 0;
    for (unsigned i = 0; i < 8; ++i) bits |= std::uint64_t(data[offset + i]) << (8 * i);
    double value;
    std::memcpy(&value, &bits, sizeof value);
    return value;
}

double decode_half(int bits) {
    int exponent = (bits >> 10) & 31;
    int fraction = bits & 1023;
    if (exponent == 31) return std::numeric_limits<double>::quiet_NaN();
    double magnitude = exponent ? std::ldexp(1024 + fraction, exponent - 25)
                                : std::ldexp(fraction, -24);
    return bits & 0x8000 ? -magnitude : magnitude;
}

ImuState decode_registers(const Bytes& data) {
    ImuState state{};
    state.counter = data[12];
    state.status = data[13];
    double squared = 0;
    bool nonzero_encoding = false;
    for (std::size_t i = 0; i < 3; ++i) {
        int raw = read_word(data, 2 * i);
        state.gyro_deg_s[i] = (raw >= 32768 ? raw - 65536 : raw) * 0.0175;
        int bits = read_word(data, 6 + 2 * i);
        // 有效单位姿态的 X 可以是负零，要看原始位。
        nonzero_encoding |= bits != 0;
        double q = decode_half(bits);
        state.quaternion_wxyz[i + 1] = q;
        squared += q * q;
    }
    state.valid = !(state.status & 7) && nonzero_encoding && squared <= 1.02;
    if (state.valid) {
        double w = std::sqrt(std::max(0.0, 1.0 - squared));
        state.quaternion_wxyz[0] = w;
        double norm = std::sqrt(w * w + squared);
        for (auto& q : state.quaternion_wxyz) q /= norm;
    } else {
        state.quaternion_wxyz.fill(std::numeric_limits<double>::quiet_NaN());
    }
    return state;
}
} // namespace

bool RadxaImu::initialize(IBus& bus) noexcept {
    bus_ = nullptr;
    auto* uart = dynamic_cast<UART3Bus*>(&bus);
    Bytes identity;
    try {
        if (!uart || !uart->read_registers(imu_id, 0, 5, identity) ||
            identity != Bytes{0, 2, 0, 0x44, 0x4d}) return false;
        bus_ = uart;
        return true;
    } catch (...) {
        return false;
    }
}

bool RadxaImu::read(Bytes& decoded_state) {
    Bytes registers;
    if (!bus_ || !bus_->read_registers(imu_id, 56, 15, registers)) return false;
    const auto state = decode_registers(registers);
    Bytes data;
    data.reserve(state_size);
    for (double value : state.gyro_deg_s) append_double(data, value);
    for (double value : state.quaternion_wxyz) append_double(data, value);
    data.push_back(state.counter);
    data.push_back(state.status);
    data.push_back(state.valid);
    decoded_state.swap(data);
    return true;
}

bool decode_imu_state(const Bytes& data, ImuState& out) noexcept {
    if (data.size() != state_size || data.back() > 1) return false;
    for (std::size_t i = 0; i < 3; ++i) out.gyro_deg_s[i] = read_double(data, 8 * i);
    for (std::size_t i = 0; i < 4; ++i) out.quaternion_wxyz[i] = read_double(data, 24 + 8 * i);
    out.counter = data[56];
    out.status = data[57];
    out.valid = data[58] != 0;
    return true;
}
} // namespace o6n
