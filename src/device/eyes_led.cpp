#include "device/eyes_led.hpp"
#include <algorithm>

namespace o6n {
bool EyesLed::initialize(IBus& bus) noexcept {
    close();
    auto* usb = dynamic_cast<USB1_Bus*>(&bus);
    if (!usb || !usb->exchange("ping", "OK lcd-diag-v1", Period{3000})) return false;
    bus_ = usb;
    return true;
}

bool EyesLed::read(Bytes& state) {
    USB1_Bus::Reply reply{};
    if (!bus_ || bus_->request("status", reply, Period{300}) != 9 ||
        std::string_view(reply.data(), 6) != "STATE " || reply[7] != ' ') return false;
    Bytes modes;
    for (char c : {reply[6], reply[8]}) {
        if (c == '-') modes.push_back(255);
        else if (c >= '0' && c <= '6') modes.push_back(c - '0');
        else return false;
    }
    state.swap(modes);
    return true;
}

bool EyesLed::accepts(const Bytes& command) const noexcept {
    return !read_only_ && command.size() == 2 && command[0] < 2 &&
           command[1] < patterns.size();
}

bool EyesLed::write(const Bytes& command) noexcept {
    if (!bus_ || !accepts(command)) return false;
    char line[16] = "lcd 0 ";
    line[4] += command[0];
    auto name = patterns[command[1]];
    std::copy(name.begin(), name.end(), line + 6);
    return bus_->exchange(line, "OK", Period{300});
}

bool EyesLed::safe_stop() noexcept {
    // 显示屏停机时保持画面。IO 线程停止后用 ping 确认通信仍然正常。
    return !bus_ || bus_->exchange("ping", "OK lcd-diag-v1", Period{300});
}

void EyesLed::close() noexcept {
    bus_ = nullptr;
}
}
