#include "device/radxa_imu.hpp"
#include "device/ft2915.hpp"
#include "o6n/robot_hal.hpp"
#include "../src/io_schedule.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <numeric>
#include <poll.h>
#include <thread>
#include <unistd.h>

using namespace o6n;
using namespace std::chrono_literals;

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); std::abort(); } } while (false)

// 在伪串口另一头模拟设备，连回显也送回来，走的就是板端那套收发代码。
struct Peer {
    int fd = posix_openpt(O_RDWR | O_NOCTTY);
    std::atomic<bool> done{false}, wrong_identity{false}, invalid_pose{false};
    std::atomic<bool> mismatch{false}, silent{false};
    std::atomic<int> moves{0}, holds{0};
    std::thread worker;
    std::string path;

    Peer() {
        CHECK(fd >= 0 && grantpt(fd) == 0 && unlockpt(fd) == 0);
        path = ptsname(fd);
        worker = std::thread(&Peer::run, this);
    }
    ~Peer() {
        done = true;
        worker.join();
        ::close(fd);
    }
    void run() {
        Bytes in;
        std::array<unsigned, 3> goals{};
        while (!done) {
            pollfd p{fd, POLLIN, 0};
            if (poll(&p, 1, 5) != 1 || !(p.revents & POLLIN)) continue;
            std::uint8_t chunk[256];
            auto n = ::read(fd, chunk, sizeof chunk);
            if (n <= 0) continue;
            in.insert(in.end(), chunk, chunk + n);
            while (in.size() >= 4 && in.size() >= 4u + in[3]) {
                Bytes req(in.begin(), in.begin() + 4 + in[3]);
                in.erase(in.begin(), in.begin() + req.size());
                CHECK(req.size() >= 8 && req[0] == 255 && req[1] == 255);
                CHECK((std::accumulate(req.begin()+2, req.end(), 0) & 255) == 255);
                unsigned id = req[2];
                if (id == 254) {
                    CHECK(req.size() == 17 && req[4] == 0x83 && req[5] == 42 && req[6] == 2);
                    for (unsigned i = 0; i < 3; ++i) {
                        CHECK(req[7+3*i] == i+1);
                        goals[i] = req[8+3*i] + 256u * req[9+3*i];
                    }
                    if (goals == std::array<unsigned,3>{11,12,13}) ++holds;
                    if (goals == std::array<unsigned,3>{300,400,500}) ++moves;
                    continue;
                }
                CHECK(req.size() == 8 && req[4] == 2);
                if (silent) continue;
                Bytes data;
                if (id == 200 && req[5] == 0) data = {0,2,0,0x44,std::uint8_t(wrong_identity ? 0 : 0x4d)};
                else if (id == 200 && req[5] == 56) {
                    data.resize(15);
                    data[0] = 0xfe; data[1] = 0xff;
                    data[7] = 0x80; data[12] = 42; data[13] = invalid_pose ? 1 : 8;
                } else {
                    CHECK(id >= 1 && id <= 3);
                    if (req[5] == 56) data = {std::uint8_t(10+id),0,7,128};
                    else {
                        CHECK(req[5] == 42);
                        auto goal = goals[id-1] + unsigned(mismatch);
                        data = {std::uint8_t(goal),std::uint8_t(goal >> 8)};
                    }
                }
                CHECK(data.size() == req[6]);
                Bytes reply{255,255,req[2],std::uint8_t(data.size()+2),0};
                reply.insert(reply.end(), data.begin(), data.end());
                reply.push_back(std::uint8_t(~std::accumulate(reply.begin()+2,reply.end(),0)));
                CHECK(::write(fd,req.data(),req.size()) == ssize_t(req.size()));
                CHECK(::write(fd,reply.data(),reply.size()) == ssize_t(reply.size()));
            }
        }
    }
};

int main() {
    constexpr auto period = UART3Bus::poll_period;
    static_assert(period == 8333333ns);
    // 用虚拟时间检查正常轮、刚好踩点和连续超期，避免测试受主机负载影响。
    constexpr Clock::time_point start{};
    static_assert(next_io_tick(start, period, start + 3ms) == start + period);
    static_assert(next_io_tick(start, period, start + period) == start + period);
    static_assert(next_io_tick(start, period, start + 20ms) == start + 3 * period);
    Peer peer;
    RobotHal hal({1ms,2ms,500ms,500ms});
    hal.add_bus("uart3", std::make_unique<UART3Bus>(peer.path), period);
    auto servos = std::make_unique<FT2915>(std::array<int,3>{1,2,3});
    auto* servo = servos.get();
    hal.add_device("servo","uart3",std::move(servos));
    hal.add_device("imu","uart3",std::make_unique<RadxaImu>());
    CHECK(hal.start());
    ServoState state{};
    CHECK(decode_servo_state(hal.state("servo")->data, state));
    CHECK(state[2].id == 3 && state[2].position == 13 && state[2].speed == -7);
    ImuState imu{};
    CHECK(decode_imu_state(hal.state("imu")->data, imu));
    CHECK(imu.valid && imu.counter == 42 && imu.status == 8 && imu.quaternion_wxyz[0] == 1);
    CHECK(std::abs(imu.gyro_deg_s[0] + 0.035) < 1e-8);
    CHECK(!servo->accepts({}) && !servo->accepts(encode_servo_command({0,4096,0})));
    CHECK(hal.permit_run() && hal.submit("servo",encode_servo_command({300,400,500})));
    auto deadline = Clock::now() + 1s;
    while (!peer.moves && Clock::now() < deadline) std::this_thread::sleep_for(1ms);
    CHECK(peer.moves == 1 && hal.stop() && peer.holds == 1);
    peer.invalid_pose = true;
    CHECK(hal.start() && decode_imu_state(hal.state("imu")->data, imu));
    CHECK(!imu.valid && std::isnan(imu.quaternion_wxyz[0]));
    peer.mismatch = true;
    CHECK(!hal.stop());
    peer.wrong_identity = true;
    CHECK(!hal.start());
    peer.silent = true;
    deadline = Clock::now() + 500ms;
    CHECK(!hal.start() && Clock::now() < deadline);
    peer.silent = false;
    peer.wrong_identity = false;
    const int previous_holds = peer.holds;
    RobotHal monitor({10ms, 10ms, 500ms, 500ms});
    monitor.add_bus("uart3", std::make_unique<UART3Bus>(peer.path), period);
    auto reader = std::make_unique<FT2915>(std::array<int,3>{1,2,3}, FT2915::Access::read_only);
    CHECK(!reader->accepts(encode_servo_command({300,400,500})));
    monitor.add_device("servo", "uart3", std::move(reader));
    monitor.add_device("imu", "uart3", std::make_unique<RadxaImu>());
    CHECK(monitor.start() && monitor.state("servo") && monitor.state("imu"));
    CHECK(monitor.stop() && peer.holds == previous_holds);
}
