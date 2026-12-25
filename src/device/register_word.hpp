#pragma once

#include "o6n/types.hpp"
#include <cstddef>

namespace o6n {
inline std::uint16_t read_word(const Bytes& data, std::size_t offset) noexcept {
    return data[offset] | (data[offset + 1] << 8);
}
inline void append_word(Bytes& data, std::uint16_t value) {
    data.push_back(std::uint8_t(value));
    data.push_back(std::uint8_t(value >> 8));
}
} // namespace o6n
