#pragma once

#include "bus/usb1_bus.hpp"
#include "device/idevice.hpp"
#include <array>

namespace o6n {
class EyesLed final : public IDevice {
public:
    explicit EyesLed(bool read_only) : read_only_(read_only) {}
    bool initialize(IBus& bus) noexcept override;
    bool read(Bytes& state) override;
    bool accepts(const Bytes& command) const noexcept override;
    bool write(const Bytes& command) noexcept override;
    bool safe_stop() noexcept override;
    void close() noexcept override;

    // 指令：[屏号, 图案]；反馈：[板端左屏模式, 右屏模式]，255 表示未知。
    inline static constexpr std::array<std::string_view, 7> patterns{
        "red", "green", "blue", "white", "black", "bars", "eye"};
    static std::string_view mode_name(std::uint8_t mode) noexcept {
        return mode < patterns.size() ? patterns[mode] : "unknown";
    }
private:
    USB1_Bus* bus_ = nullptr;
    const bool read_only_;
};
}
