#pragma once

#include "bus/ibus.hpp"
#include <string>
#include <utility>

namespace o6n {

// 由 HAL 的 UART3 线程串行调用，半双工收发方向由串口适配器切换。
class UART3Bus final : public IBus {
public:
    static constexpr auto poll_period = std::chrono::nanoseconds{1'000'000'000} / 120;
    explicit UART3Bus(std::string path) : path_(std::move(path)) {}
    ~UART3Bus() override { close(); }
    UART3Bus(const UART3Bus&) = delete;
    UART3Bus& operator=(const UART3Bus&) = delete;
    bool open() noexcept override;
    void close() noexcept override;
    bool read_registers(std::uint8_t id, std::uint8_t address, std::uint8_t count, Bytes& out);
    struct Entry {
        std::uint8_t id;
        Bytes data;
    };
    bool sync_write(std::uint8_t address, std::uint8_t width, const std::vector<Entry>& entries);
private:
    std::string path_;
    int fd_ = -1;
};

} // namespace o6n
