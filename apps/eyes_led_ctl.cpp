#include "device/eyes_led.hpp"
#include <algorithm>
#include <iostream>

int main(int argc, char** argv) {
    using namespace o6n;
    const bool ping = argc == 3 && std::string_view(argv[2]) == "ping";
    const bool status = argc == 3 && std::string_view(argv[2]) == "status";
    Bytes command;
    if (!ping && !status) {
        if (argc != 4 || (std::string_view(argv[2]) != "0" && std::string_view(argv[2]) != "1")) {
            std::cerr << "Usage: eyes_led_ctl PORT {ping|status} | PORT {0|1} {red|green|blue|white|black|bars|eye}\n";
            return 2;
        }
        auto it = std::find(EyesLed::patterns.begin(), EyesLed::patterns.end(), argv[3]);
        if (it == EyesLed::patterns.end()) {
            std::cerr << "Unknown pattern: " << argv[3] << '\n';
            return 2;
        }
        command = {static_cast<std::uint8_t>(argv[2][0] - '0'),
                   static_cast<std::uint8_t>(it - EyesLed::patterns.begin())};
    }
    USB1_Bus bus(argv[1]);
    EyesLed eyes(false);
    if (!bus.open()) { std::cerr << "Cannot open or configure " << argv[1] << '\n'; return 1; }
    if (!eyes.initialize(bus)) { std::cerr << "F101 handshake failed\n"; return 1; }
    if (status) {
        Bytes state;
        if (!eyes.read(state)) { std::cerr << "F101 status query failed\n"; return 1; }
        std::cout << "left=" << EyesLed::mode_name(state[0]) << " right=" << EyesLed::mode_name(state[1]) << '\n';
        return 0;
    }
    if (!ping && !eyes.write(command)) { std::cerr << "Display command failed\n"; return 1; }
    if (ping) std::cout << "OK lcd-diag-v1\n";
    else std::cout << "OK screen " << argv[2] << ' ' << argv[3] << '\n';
    return 0;
}
