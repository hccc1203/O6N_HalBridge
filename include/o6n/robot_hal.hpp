#pragma once

#include "o6n/bus_manager.hpp"
#include "o6n/command_store.hpp"
#include "o6n/device_manager.hpp"
#include "o6n/safety_manager.hpp"

#include <condition_variable>
#include <thread>

namespace o6n {

// 注册设备、启动和停机都交给同一个线程。注册完成后，业务线程可以读状态、申请运行或提交指令。
class RobotHal {
public:
    explicit RobotHal(Timing timing);
    void configure(const Config& config);
    ~RobotHal();
    void add_bus(std::string id, std::unique_ptr<IBus> driver, Clock::duration period);
    void add_device(std::string id, std::string bus_id, std::unique_ptr<IDevice> driver);
    // 所有设备都有新反馈才算启动成功。要发指令，还得先调用 permit_run()。
    bool start();
    bool stop() noexcept;
    bool permit_run();
    // 返回 true 表示指令已收下（仅在 running 态）。控制线程随后校验，IO 线程再负责下发。
    bool submit(const std::string& id, Bytes command);
    std::optional<Sample> state(const std::string& id) const { return states_.get(id); }
    SafetyMode mode() const noexcept { return safety_.mode(); }
private:
    BusManager buses_;
    DeviceManager devices_;
    StateStore states_;
    SafetyManager safety_;
    // fault 前是 ready 还是 running，恢复时回到它（ready 不能自动升到 running，否则绕过 permit）。
    SafetyMode prior_mode_{SafetyMode::ready};
    std::mutex commands_mutex_;
    // commands_ 放待检查的指令（DDS 回调写入、ControlLoop 读取），
    // approved_ 放等着下发的指令。两处都按设备保留最新一条，新命令覆盖旧命令。
    CommandStore commands_;
    std::map<std::string, Sample> approved_;
    bool active_ = false;
    std::atomic<bool> quitting_{false};
    std::mutex wait_mutex_;
    std::condition_variable wake_;
    std::vector<std::thread> workers_;
    void io_loop(const std::string& bus_id, Clock::duration period);
    void control_loop();
    void monitor_loop();
    bool wait_until(Clock::time_point deadline);
    void fault();
    // 反馈重新变新鲜后，fault 自动回到 running。只允许从 fault 恢复，正常流程仍走 permit_run。
    bool recover();
};

} // namespace o6n
