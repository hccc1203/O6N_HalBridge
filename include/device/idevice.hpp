#pragma once

#include "bus/ibus.hpp"

namespace o6n {

class IDevice {
public:
    virtual ~IDevice();
    virtual bool initialize(IBus& bus) noexcept = 0;
    virtual bool read(Bytes& decoded_state) = 0;
    // 控制线程在这里检查指令。检查不能改设备状态，还要允许 IO 线程同时读写。
    virtual bool accepts(const Bytes& command) const noexcept = 0;
    virtual bool write(const Bytes& command) noexcept = 0;
    // 等设备确认安全动作，超时就返回失败。即使初始化只做到一半，也要能调用。
    virtual bool safe_stop() noexcept = 0;
    virtual void close() noexcept = 0;
};

} // namespace o6n
