#include "device/ft2915.hpp"
#include "device/radxa_imu.hpp"
#include "o6n/robot_hal.hpp"

#include <charconv>
#include <csignal>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string_view>

namespace {
using namespace o6n;
using namespace std::chrono_literals;
volatile std::sig_atomic_t interrupted = 0;

void interrupt(int) { interrupted = 1; }

int parse_id(std::string_view value) {
    int id;
    auto end = value.data() + value.size();
    auto result = std::from_chars(value.data(), end, id);
    if (result.ec != std::errc{} || result.ptr != end) throw std::invalid_argument("舵机 ID 要填整数");
    return id;
}

bool print_feedback(const RobotHal& hal) {
    const auto imu_sample = hal.state("imu");
    const auto servo_sample = hal.state("servo");
    ImuState imu{};
    ServoState servos{};
    if (!imu_sample || !servo_sample || !decode_imu_state(imu_sample->data, imu) ||
        !decode_servo_state(servo_sample->data, servos)) return false;

    std::cout << "imu counter=" << unsigned(imu.counter) << " status=0x" << std::hex
              << unsigned(imu.status) << std::dec << " valid=" << imu.valid << " gyro_deg_s=";
    for (double axis : imu.gyro_deg_s) std::cout << ' ' << axis;
    std::cout << " quat_wxyz=";
    for (double q : imu.quaternion_wxyz) std::cout << ' ' << q;
    std::cout << '\n';
    for (const auto& servo : servos)
        std::cout << "servo " << servo.id << " pos_tick=" << servo.position
                  << " speed_raw=" << servo.speed << '\n';
    std::cout << '\n' << std::flush;
    return bool(std::cout);
}
} // namespace

int main(int argc, char** argv) try {
    if (argc != 5) {
        std::cerr << "用法: uart3_monitor DEVICE ID1 ID2 ID3\n";
        return 2;
    }
    std::array<int, 3> ids{parse_id(argv[2]), parse_id(argv[3]), parse_id(argv[4])};
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
    RobotHal hal({10ms, 20ms, 500ms, 500ms});
    hal.add_bus("uart3", std::make_unique<UART3Bus>(argv[1]), UART3Bus::poll_period);
    hal.add_device("servo", "uart3", std::make_unique<FT2915>(ids, FT2915::Access::read_only));
    hal.add_device("imu", "uart3", std::make_unique<RadxaImu>());
    if (!hal.start()) {
        std::cerr << "采集启动失败，请检查 " << argv[1]
                  << " 的路径、读写权限、串口占用和设备 ID。\n";
        return 1;
    }
    std::cout << std::fixed << std::setprecision(4);
    while (!interrupted && hal.mode() == SafetyMode::ready) {
        if (!print_feedback(hal)) {
            std::cerr << "读取或输出反馈失败。\n";
            return 1;
        }
        std::this_thread::sleep_for(100ms);
    }
    const bool fault = hal.mode() == SafetyMode::fault;
    if (fault) std::cerr << "设备反馈中断，采集已停止。\n";
    return hal.stop() && !fault ? 0 : 1;
} catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
}
