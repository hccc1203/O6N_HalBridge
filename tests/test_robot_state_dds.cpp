#include "o6n/dds/robot_state_publisher.hpp"
#include "RobotState.h"

#include <chrono>
#include <cstdlib>
#include <cstdint>
#include <thread>

using namespace o6n;
using namespace std::chrono_literals;

static void check(bool condition) {
    if (!condition) std::abort();
}

int main() {
    // 裸订阅端，收 publisher 发出的样本。
    auto participant = dds_create_participant(DDS_DOMAIN_DEFAULT, nullptr, nullptr);
    check(participant >= 0);
    auto topic = dds_create_topic(participant, &Telemetry_RobotState_desc,
                                  robot_state_topic, nullptr, nullptr);
    check(topic >= 0);
    dds_qos_t* qos = dds_create_qos();
    check(qos != nullptr);
    dds_qset_reliability(qos, DDS_RELIABILITY_BEST_EFFORT, 0);
    dds_qset_history(qos, DDS_HISTORY_KEEP_LAST, 1);
    dds_qset_durability(qos, DDS_DURABILITY_VOLATILE);
    auto reader = dds_create_reader(participant, topic, qos, nullptr);
    dds_delete_qos(qos);
    check(reader >= 0);

    RobotStatePublisher publisher;
    publisher.start([&](RobotStateSample& msg) {
        msg.safety_mode = 2;
        msg.servo[0].id = 12;
        msg.servo[0].position = 1234;
        msg.servo[0].speed = -56;
        msg.servo[1].id = 13;
        msg.servo[1].position = 2345;
        msg.servo[1].speed = 78;
        msg.servo[2].id = 14;
        msg.servo[2].position = 3456;
        msg.servo[2].speed = 0;
        msg.imu.gyro_deg_s = {1.5, -2.5, 3.5};
        msg.imu.quaternion_wxyz = {0.9, 0.1, 0.2, 0.3};
        msg.imu.counter = 7;
        msg.imu.status = 0;
        msg.imu.valid = 1;
        msg.eyes.left_mode = 3;
        msg.eyes.right_mode = 5;
    }, 5ms);

    // 收第一条验证字段，再收一条验证 sequence 在涨（证明持续发布）。
    bool got_first = false, got_second = false;
    std::uint64_t first_seq = 0;
    auto deadline = std::chrono::steady_clock::now() + 2s;
    while (!got_second && std::chrono::steady_clock::now() < deadline) {
        Telemetry_RobotState sample{};
        void* buffer = &sample;
        dds_sample_info_t info{};
        if (dds_take(reader, &buffer, &info, 1, 1) == 1 && info.valid_data) {
            if (!got_first) {
                first_seq = sample.sequence_number;
                check(sample.safety_mode == 2);
                check(sample.servo[0].id == 12);
                check(sample.servo[0].position == 1234);
                check(sample.servo[0].speed == -56);
                check(sample.servo[1].position == 2345);
                check(sample.servo[2].position == 3456);
                check(sample.imu.gyro_deg_s[0] == 1.5);
                check(sample.imu.gyro_deg_s[1] == -2.5);
                check(sample.imu.gyro_deg_s[2] == 3.5);
                check(sample.imu.quaternion_wxyz[0] == 0.9);
                check(sample.imu.quaternion_wxyz[3] == 0.3);
                check(sample.imu.counter == 7);
                check(sample.imu.valid == 1);
                check(sample.eyes.left_mode == 3);
                check(sample.eyes.right_mode == 5);
                got_first = true;
            } else if (sample.sequence_number > first_seq) {
                got_second = true;
            }
        }
        std::this_thread::sleep_for(1ms);
    }
    check(got_first && got_second);

    publisher.stop();
    dds_delete(reader);
    dds_delete(topic);
    dds_delete(participant);
    return 0;
}
