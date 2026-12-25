#include "o6n/dds/device_command_reader.hpp"
#include "DeviceCommand.h"

#include <charconv>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <iostream>
#include <optional>
#include <string_view>
#include <thread>

namespace {
volatile std::sig_atomic_t quitting = 0;
void request_stop(int) { quitting = 1; }

template <class T>
std::optional<T> parse(std::string_view text) {
    T value{};
    auto end = text.data() + text.size();
    auto [ptr, ec] = std::from_chars(text.data(), end, value);
    if (ec != std::errc{} || ptr != end) return std::nullopt;
    return value;
}
}

int main(int argc, char** argv) {
    using namespace o6n;
    using namespace std::chrono_literals;

    constexpr auto usage =
        "Usage: dds_command_pub S0 S1 S2 [--rate HZ] [--screen IDX PATTERN] [--motor RAD]\n";
    if (argc < 4) { std::cerr << usage; return 2; }

    MotionControl_DeviceCommand sample{};
    for (int i = 0; i < 3; ++i) {
        auto tick = parse<int>(argv[1 + i]);
        if (!tick || *tick < 0 || *tick > 4095) {
            std::cerr << "servo tick out of 0..4095: " << argv[1 + i] << '\n';
            return 2;
        }
        sample.servo_position[i] = static_cast<std::uint16_t>(*tick);
    }
    int rate_hz = 0; // 0 表示只发一次
    for (int i = 4; i < argc; ++i) {
        std::string_view arg(argv[i]);
        if (arg == "--rate") {
            if (i + 1 >= argc) { std::cerr << usage; return 2; }
            auto rate = parse<int>(argv[++i]);
            if (!rate || *rate <= 0 || *rate > 1000000) { std::cerr << "bad rate\n"; return 2; }
            rate_hz = *rate;
        } else if (arg == "--screen") {
            if (i + 2 >= argc) { std::cerr << usage; return 2; }
            auto idx = parse<int>(argv[++i]);
            auto pattern = parse<int>(argv[++i]);
            if (!idx || !pattern || *idx < 0 || *idx > 1 || *pattern < 0 || *pattern > 6) {
                std::cerr << "screen is IDX(0..1) PATTERN(0..6)\n";
                return 2;
            }
            sample.screen_index = static_cast<std::uint8_t>(*idx);
            sample.screen_pattern = static_cast<std::uint8_t>(*pattern);
        } else if (arg == "--motor") {
            if (i + 1 >= argc) { std::cerr << usage; return 2; }
            auto rad = parse<float>(argv[++i]);
            if (!rad) { std::cerr << "bad motor rad\n"; return 2; }
            sample.motor_position_rad = *rad;
        } else {
            std::cerr << usage;
            return 2;
        }
    }

    auto participant = dds_create_participant(DDS_DOMAIN_DEFAULT, nullptr, nullptr);
    if (participant < 0) { std::cerr << "DDS participant failed\n"; return 1; }
    auto topic = dds_create_topic(participant, &MotionControl_DeviceCommand_desc,
                                  device_command_topic, nullptr, nullptr);
    if (topic < 0) { dds_delete(participant); std::cerr << "DDS topic failed\n"; return 1; }
    dds_qos_t* qos = dds_create_qos();
    dds_qset_reliability(qos, DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_durability(qos, DDS_DURABILITY_VOLATILE);
    auto writer = dds_create_writer(participant, topic, qos, nullptr);
    dds_delete_qos(qos);
    if (writer < 0) {
        dds_delete(topic);
        dds_delete(participant);
        std::cerr << "DDS writer failed\n";
        return 1;
    }

    // 等订阅端匹配上再发，避免 BEST_EFFORT 第一条丢。
    {
        bool matched = false;
        dds_publication_matched_status_t status{};
        for (int tries = 0; tries < 200 && !matched; ++tries) {
            matched = dds_get_publication_matched_status(writer, &status) >= 0 && status.current_count >= 1;
            if (!matched) std::this_thread::sleep_for(10ms);
        }
        if (!matched) {
            std::cerr << "no subscriber on " << device_command_topic << " within 2s\n";
            dds_delete(writer);
            dds_delete(topic);
            dds_delete(participant);
            return 1;
        }
    }

    std::signal(SIGINT, request_stop);
    std::signal(SIGTERM, request_stop);

    if (rate_hz == 0) {
        if (dds_write(writer, &sample) < 0) { std::cerr << "write failed\n"; return 1; }
        std::cout << "published one DeviceCommand (servo " << sample.servo_position[0] << ' '
                  << sample.servo_position[1] << ' ' << sample.servo_position[2] << ")\n";
    } else {
        const auto period = std::chrono::nanoseconds{1'000'000'000} / rate_hz;
        while (!quitting) {
            if (dds_write(writer, &sample) < 0) { std::cerr << "write failed\n"; return 1; }
            ++sample.command_sequence;
            std::this_thread::sleep_for(period);
        }
        std::cout << "stopped\n";
    }

    dds_delete(writer);
    dds_delete(topic);
    dds_delete(participant);
    return 0;
}
