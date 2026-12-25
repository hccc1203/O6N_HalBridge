#pragma once

#include "o6n/types.hpp"

namespace o6n {

// 这一轮用时过长时，跳到下一个还能赶上的时刻，别挤在一起补读。
constexpr Clock::time_point next_io_tick(Clock::time_point last_tick, Clock::duration period,
                                         Clock::time_point now) {
    auto next = last_tick + period;
    if (now <= next) return next;
    auto remainder = (now - next) % period;
    return remainder == Clock::duration::zero() ? now : now + (period - remainder);
}

} // namespace o6n
