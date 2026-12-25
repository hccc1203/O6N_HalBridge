#pragma once

#include "o6n/types.hpp"

namespace o6n {

class IBus {
public:
    virtual ~IBus();
    virtual bool open() noexcept = 0;
    virtual void close() noexcept = 0;
};

// 具体的 CAN 驱动负责按帧 ID 收发数据。收发都要有超时，免得停机时一直等。
class CanBus : public IBus {
public:
    virtual bool send(std::uint32_t id, const Bytes& data) = 0;
    virtual bool receive(std::uint32_t& id, Bytes& data) = 0;
};

// I2C-2 和 I2C-4 各注册一个实例，共用这套读写接口。
class I2cBus : public IBus {
public:
    virtual bool transfer(std::uint16_t address, const Bytes& tx, Bytes& rx) = 0;
};

} // namespace o6n
