#pragma once

#include "bus/ibus.hpp"
#include <array>
#include <string>
#include <string_view>
#include <utility>

namespace o6n {
// 一个 IO 线程负责这条 CDC 串口，每条指令等到板端回复后才能发下一条。
class USB1_Bus final : public IBus {
public:
    explicit USB1_Bus(std::string path) : path_(std::move(path)) {}
    ~USB1_Bus() override { close(); }
    USB1_Bus(const USB1_Bus&) = delete;
    USB1_Bus& operator=(const USB1_Bus&) = delete;
    bool open() noexcept override;
    void close() noexcept override;
    bool exchange(std::string_view command, std::string_view expected, Period timeout) noexcept;
    using Reply = std::array<char, 64>;
    int request(std::string_view command, Reply& buffer, Period timeout) noexcept;
private:
    std::string path_;
    int fd_ = -1;
};
}
