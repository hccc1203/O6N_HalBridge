#include "device/eyes_led.hpp"
#include "o6n/robot_hal.hpp"
#include <iostream>

using namespace o6n;
using namespace std::chrono_literals;

static bool set_left(RobotHal& hal, std::uint8_t left, std::uint8_t right) {
    if (!hal.submit("EyesLed", {0, left})) return false;
    const auto deadline = Clock::now() + 1s;
    while (Clock::now() < deadline && hal.mode() == SafetyMode::running) {
        const auto sample = hal.state("EyesLed");
        if (sample && sample->data == Bytes{left, right}) return true;
        std::this_thread::sleep_for(5ms);
    }
    return false;
}

int main(int argc, char** argv) {
    if (argc != 2) {
        std::cerr << "Usage: eyes_io_smoke eyes_led.yaml\n";
        return 2;
    }
    auto config = load_config(argv[1]);
    if (config.devices.size() != 1 || config.devices[0].name != "EyesLed" ||
        config.devices[0].type != "eyes_led") return 2;
    RobotHal hal(config.timing);
    hal.configure(config);
    if (!hal.start() || !hal.permit_run()) return 1;
    auto original = hal.state("EyesLed");
    if (!original || original->data.size() != 2 ||
        original->data[0] >= EyesLed::patterns.size()) return 1;
    const auto left = original->data[0], right = original->data[1];
    const std::uint8_t test_mode = left == 0 ? 1 : 0;
    bool changed = set_left(hal, test_mode, right);
    bool restored = set_left(hal, left, right);
    auto first = hal.state("EyesLed");
    if (!changed || !restored || !first) return 1;
    auto last = first->time;
    unsigned intervals = 0;
    const auto deadline = Clock::now() + 2s;
    while (Clock::now() < deadline && intervals < 10 && hal.mode() == SafetyMode::running) {
        auto sample = hal.state("EyesLed");
        if (!sample || sample->data != original->data) return 1;
        if (sample->time != last) {
            last = sample->time;
            ++intervals;
        }
        std::this_thread::sleep_for(2ms);
    }
    if (intervals != 10 || !hal.stop()) return 1;
    auto elapsed = std::chrono::duration<double>(last - first->time).count();
    std::cout << "left=" << EyesLed::mode_name(left) << " -> " << EyesLed::mode_name(test_mode)
              << " -> " << EyesLed::mode_name(left) << ", right=" << EyesLed::mode_name(right)
              << ", feedback=" << intervals / elapsed << " Hz\n";
    return elapsed >= 0.85 && elapsed <= 1.15 ? 0 : 1;
}
