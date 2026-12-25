#include "o6n/robot_hal.hpp"

#include <atomic>
#include <cstdlib>
#include <thread>

using namespace o6n;
using namespace std::chrono_literals;

static void check(bool condition) {
    if (!condition) std::abort();
}

struct Bus final : IBus {
    bool open() noexcept override { opened = true; return true; }
    void close() noexcept override { opened = false; }
    bool opened = false;
};

struct Device final : IDevice {
    bool initialize(IBus& bus) noexcept override {
        return static_cast<Bus&>(bus).opened;
    }
    bool read(Bytes& state) override {
        state = {42};
        return healthy;
    }
    bool accepts(const Bytes& command) const noexcept override {
        return command.size() == 1 && command.front() == 7;
    }
    bool write(const Bytes&) noexcept override { ++writes; return true; }
    bool safe_stop() noexcept override { ++stops; return true; }
    void close() noexcept override {}
    std::atomic<bool> healthy{true};
    std::atomic<int> writes{0}, stops{0};
};

template<class Predicate>
static void await(Predicate ready) {
    auto deadline = Clock::now() + 2s;
    while (!ready() && Clock::now() < deadline) std::this_thread::sleep_for(1ms);
    check(ready());
}

int main() {
    RobotHal hal({1ms, 2ms, 500ms, 500ms});
    auto bus = std::make_unique<Bus>();
    auto device = std::make_unique<Device>();
    auto* driver = device.get();
    auto* transport = bus.get();
    hal.add_bus("can0", std::move(bus), 1ms);
    hal.add_device("motor0", "can0", std::move(device));
    check(hal.start());
    check(!hal.submit("motor0", {7}));
    check(hal.state("motor0")->data == Bytes{42});
    check(hal.permit_run());
    check(hal.submit("motor0", {7}));
    await([&] { return driver->writes == 1; });
    // 模拟运行中突然读不到反馈：进入 fault 并安全停下设备，但进程和线程都还活着。
    driver->healthy = false;
    await([&] { return hal.mode() == SafetyMode::fault && driver->stops > 0; });
    check(!hal.permit_run());
    check(!hal.submit("motor0", {7}));
    // 反馈恢复新鲜后，HAL 自动从 fault 回到 running，无需重新 permit_run。
    driver->healthy = true;
    await([&] { return hal.mode() == SafetyMode::running; });
    check(hal.submit("motor0", {7}));
    await([&] { return driver->writes == 2; });
    hal.stop();
    check(!transport->opened);
    driver->healthy = true;
    check(hal.start());
    check(hal.permit_run());
    // 坏命令（驱动只接受 7）只被丢弃并告警，不触发 fault，系统保持 running。
    check(hal.submit("motor0", {9}));
    std::this_thread::sleep_for(10ms);
    check(hal.mode() == SafetyMode::running);
    check(driver->writes == 2);
    hal.stop();
    check(driver->writes == 2);

    driver->healthy = false;
    check(!hal.start());
    // 初始化失败不再进 fault，而是停在 inhibited，方便上层周期重试。
    check(hal.mode() == SafetyMode::inhibited && !transport->opened);
    check(!hal.state("motor0").has_value());
    // 设备恢复健康后，重试 start 直接成功，进程不用重启。
    driver->healthy = true;
    check(hal.start());
    check(hal.permit_run());
    hal.stop();
    check(!transport->opened);
    // 设备引用不存在的总线：init 失败同样停在 inhibited。
    hal.add_device("unbound", "missing", std::make_unique<Device>());
    check(!hal.start());
    check(hal.mode() == SafetyMode::inhibited && !transport->opened);
    check(!hal.permit_run());
}
