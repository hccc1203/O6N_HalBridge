#include "o6n/dds/robot_state_publisher.hpp"
#include "RobotState.h"

#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <string_view>
#include <thread>

namespace {
volatile std::sig_atomic_t quitting = 0;
void request_stop(int) { quitting = 1; }
}

int main(int argc, char** argv) {
    using namespace o6n;
    using namespace std::chrono_literals;

    bool show_rate = false;
    for (int i = 1; i < argc; ++i) {
        std::string_view arg(argv[i]);
        if (arg == "--rate") show_rate = true;
        else {
            std::cerr << "Usage: dds_state_sub [--rate]\n";
            return 2;
        }
    }

    auto participant = dds_create_participant(DDS_DOMAIN_DEFAULT, nullptr, nullptr);
    if (participant < 0) { std::cerr << "DDS participant failed\n"; return 1; }
    auto topic = dds_create_topic(participant, &Telemetry_RobotState_desc,
                                  robot_state_topic, nullptr, nullptr);
    if (topic < 0) { dds_delete(participant); std::cerr << "DDS topic failed\n"; return 1; }
    dds_qos_t* qos = dds_create_qos();
    dds_qset_reliability(qos, DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_durability(qos, DDS_DURABILITY_VOLATILE);
    auto reader = dds_create_reader(participant, topic, qos, nullptr);
    dds_delete_qos(qos);
    if (reader < 0) {
        dds_delete(topic);
        dds_delete(participant);
        std::cerr << "DDS reader failed\n";
        return 1;
    }

    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);
    std::cout << "listening on " << robot_state_topic << '\n';

    std::uint64_t count = 0;
    auto window_start = std::chrono::steady_clock::now();
    while (!quitting) {
        bool got = false;
        Telemetry_RobotState sample{};
        void* buffer = &sample;
        dds_sample_info_t info{};
        while (dds_take(reader, &buffer, &info, 1, 1) == 1) {
            if (!info.valid_data) continue;
            got = true;
            ++count;
            if (show_rate) continue; // 只统计，不逐条打印。
            std::cout << "seq=" << sample.sequence_number
                      << " mode=" << static_cast<int>(sample.safety_mode)
                      << " servo=";
            for (std::size_t i = 0; i < 3; ++i)
                std::cout << static_cast<int>(sample.servo[i].id) << ':' << sample.servo[i].position
                          << ':' << sample.servo[i].speed << (i < 2 ? " " : "");
            std::cout << " gyro_deg_s=[";
            for (std::size_t i = 0; i < 3; ++i)
                std::cout << sample.imu.gyro_deg_s[i] << (i < 2 ? "," : "");
            std::cout << "] quat_wxyz=[";
            for (std::size_t i = 0; i < 4; ++i)
                std::cout << sample.imu.quaternion_wxyz[i] << (i < 3 ? "," : "");
            std::cout << "] imu_valid=" << static_cast<int>(sample.imu.valid)
                      << " eyes=" << static_cast<int>(sample.eyes.left_mode)
                      << '/' << static_cast<int>(sample.eyes.right_mode)
                      << " motor_pos_rad[0]=" << sample.motor_position_rad[0] << '\n';
        }
        if (!got) std::this_thread::sleep_for(1ms);

        if (show_rate) {
            const auto now = std::chrono::steady_clock::now();
            if (now - window_start >= 1s) {
                const double hz = count / std::chrono::duration<double>(now - window_start).count();
                std::cout << "received " << count << " samples in "
                          << std::chrono::duration<double>(now - window_start).count()
                          << "s (" << hz << " Hz)\n";
                count = 0;
                window_start = now;
            }
        }
    }

    dds_delete(reader);
    dds_delete(topic);
    dds_delete(participant);
    return 0;
}
