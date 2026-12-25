#pragma once

#include "bus/uart3_bus.hpp"
#include "device/idevice.hpp"
#include <array>

namespace o6n {

struct ImuState {
    std::array<double, 3> gyro_deg_s;
    std::array<double, 4> quaternion_wxyz;
    std::uint8_t counter, status;
    bool valid;
};
bool decode_imu_state(const Bytes& data, ImuState& out) noexcept;

class RadxaImu final : public IDevice {
public:
    bool initialize(IBus& bus) noexcept override;
    bool read(Bytes& decoded_state) override;
    bool accepts(const Bytes&) const noexcept override { return false; }
    bool write(const Bytes&) noexcept override { return false; }
    bool safe_stop() noexcept override { return true; }
    void close() noexcept override { bus_ = nullptr; }
private:
    UART3Bus* bus_ = nullptr;
};

} // namespace o6n
