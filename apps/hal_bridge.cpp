#include "o6n/config.hpp"
#include "o6n/dds/device_command_reader.hpp"
#include "o6n/dds/robot_state_publisher.hpp"
#include "o6n/robot_hal.hpp"
#include "device/ft2915.hpp"
#include "state_output.hpp"
#include "state_publish.hpp"
#include <spdlog/spdlog.h>
#include <csignal>
#include <iostream>
#include <optional>
#include <string_view>

namespace {
volatile std::sig_atomic_t quitting = 0;
void request_stop(int) { quitting = 1; }

// 按设备类型找名字，避免把配置里的 servos/EyesLed 写死。
std::optional<std::string> device_name_by_type(const o6n::Config& config, std::string_view type) {
    for (const auto& device : config.devices)
        if (device.type == type) return device.name;
    return std::nullopt;
}
}

int main(int argc, char** argv) {
    using namespace o6n;
    using namespace std::chrono_literals;
    spdlog::set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%l] %v");
    spdlog::flush_on(spdlog::level::info);
    int exit_code = 0;
    try {
        if (argc < 2) {
            std::cerr << "Usage: hal_bridge CONFIG.yaml [--print-state] [--permit-run]\n";
            return 2;
        }
        bool print_state = false;
        bool permit_run = false;
        for (int i = 2; i < argc; ++i) {
            std::string_view arg(argv[i]);
            if (arg == "--print-state") print_state = true;
            else if (arg == "--permit-run") permit_run = true;
            else {
                std::cerr << "Usage: hal_bridge CONFIG.yaml [--print-state] [--permit-run]\n";
                return 2;
            }
        }
        spdlog::info("Logger initialized; loading {}", argv[1]);
        auto config = load_config(argv[1]);
        RobotHal hal(config.timing);
        spdlog::info("StateStore and SafetyManager initialized");
        hal.configure(config);
        std::signal(SIGINT, request_stop);
        std::signal(SIGTERM, request_stop);
        {
            // publisher 先起：初始化期间也持续发 /RobotState，让上层从启动就看到
            // inhibited（safety_mode=0）——「HAL 还活着，正在初始化」。fault 时同理发 3。
            RobotStatePublisher publisher;
            publisher.start([&hal, &config](RobotStateSample& msg) {
                fill_robot_state(hal, config, msg);
            }); // 默认 5ms = 200Hz
            spdlog::info("publishing on {}", robot_state_topic);

            // 初始化失败不退出：停在 inhibited 周期重试，报错后等 2s 再来。只有信号才停。
            while (!quitting && !hal.start()) {
                spdlog::warn("HAL initialization failed; staying inhibited, retrying in 2s");
                for (int i = 0; i < 20 && !quitting; ++i) std::this_thread::sleep_for(100ms);
            }

            if (!quitting) {
                spdlog::info("HAL ready; waiting for run permission; feedback collection active");
                const auto servo = device_name_by_type(config, "ft2915");
                const auto screen = device_name_by_type(config, "eyes_led");
                if (permit_run) {
                    if (hal.permit_run()) spdlog::info("run permitted");
                    else { spdlog::error("permit_run failed"); exit_code = 1; }
                }
                {
                    // reader 要包住主循环，退出时先析构它再停 HAL，回调不会再写 CommandStore。
                    DeviceCommandReader reader([&hal, servo, screen](const DeviceCommand& command) {
                        if (servo && !hal.submit(*servo, encode_servo_command(
                            {command.servo_position[0], command.servo_position[1],
                             command.servo_position[2]}))) {
                            spdlog::debug("servo command rejected（未 permit_run）");
                        }
                        if (screen && !hal.submit(*screen, Bytes{command.screen_index, command.screen_pattern})) {
                            spdlog::debug("screen command rejected（未 permit_run）");
                        }
                        spdlog::debug("motor target {} rad（暂无电机设备，忽略）", command.motor_position_rad);
                    });
                    spdlog::info("listening on {}", device_command_topic);
                    // 不因 fault 退出主循环：fault 只是切到 safety_mode=3 继续发状态，
                    // HAL 还活着，反馈恢复后会自动回到 running。只有信号才停。
                    while (!quitting) {
                        if (print_state) print_states(hal, config);
                        std::this_thread::sleep_for(100ms);
                    }
                } // reader 先析构，先于 publisher.stop 和 hal.stop
            }

            publisher.stop(); // 先停发布线程，再停 HAL（析构时的 stop() 幂等）
            if (!hal.stop()) {
                spdlog::error("Device safe-stop failed");
                exit_code = 1;
            }
            spdlog::info("HAL stopped; devices and buses closed");
        }
    } catch (const std::exception& e) {
        spdlog::error("HAL failed: {}", e.what());
        exit_code = 1;
    }
    spdlog::shutdown();
    return exit_code;
}
