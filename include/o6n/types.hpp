#pragma once

#include <chrono>
#include <cstdint>
#include <vector>

namespace o6n {

using Clock = std::chrono::steady_clock;
using Period = std::chrono::milliseconds;
using Bytes = std::vector<std::uint8_t>;

} // namespace o6n
