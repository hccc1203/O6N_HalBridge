#include "o6n/robot_hal.hpp"
#include "io_schedule.hpp"
#include <spdlog/spdlog.h>

#include <stdexcept>
#include <utility>

namespace o6n {

RobotHal::RobotHal(Timing timing) : safety_(states_, timing) {}
RobotHal::~RobotHal() { stop(); }

void RobotHal::configure(const Config& config) {
    if (active_ || !buses_.buses_.empty() || !devices_.devices_.empty())
        throw std::logic_error("configure requires an empty, inactive HAL");
    try {
        for (const auto& bus : config.buses) buses_.add(bus);
        for (const auto& device : config.devices) {
            devices_.add(device, buses_);
            states_.slots_.try_emplace(device.name);
        }
    } catch (...) {
        devices_.devices_.clear();
        buses_.buses_.clear();
        states_.slots_.clear();
        throw;
    }
}

void RobotHal::add_bus(std::string id, std::unique_ptr<IBus> driver, Clock::duration period) {
    if (active_) throw std::logic_error("cannot register during operation");
    buses_.add(std::move(id), std::move(driver), period);
}

void RobotHal::add_device(std::string id, std::string bus_id, std::unique_ptr<IDevice> driver) {
    if (active_) throw std::logic_error("cannot register during operation");
    devices_.add(id, std::move(bus_id), std::move(driver));
    states_.slots_.try_emplace(id);
}

void RobotHal::fault() {
    const SafetyMode prior = mode();
    if (prior == SafetyMode::fault) return; // 已在 fault，幂等，避免重复日志和清理。
    prior_mode_ = prior;
    safety_.set(SafetyMode::fault);
    // 故障立刻丢弃所有待检查/待下发的指令，恢复后从干净状态继续，不留陈旧命令。
    commands_.clear();
    {
        std::lock_guard lock(commands_mutex_);
        approved_.clear();
    }
    spdlog::warn("HAL entered fault state");
    std::lock_guard lock(wait_mutex_);
    wake_.notify_all();
}

bool RobotHal::wait_until(Clock::time_point deadline) {
    std::unique_lock lock(wait_mutex_);
    // fault 不再唤醒 worker 线程退出，只有 quitting_ 才让它们结束，这样故障期间仍能继续读反馈并等待恢复。
    return wake_.wait_until(lock, deadline, [&] {
        return quitting_.load();
    });
}

bool RobotHal::start() {
    if (active_) return false;
    active_ = true;
    quitting_ = false;
    safety_.set(SafetyMode::inhibited);
    // 重启也要等这一轮的反馈，上次运行留下的样本不能算数。
    for (auto& [id, slot] : states_.slots_) {
        std::lock_guard lock(slot.mutex);
        slot.value.reset();
    }
    try {
        if (buses_.open_all() && devices_.initialize_all(buses_)) {
            for (const auto& [id, bus] : buses_.buses_) {
                workers_.emplace_back(&RobotHal::io_loop, this, id, bus.period);
                spdlog::info("Started IO thread for {}", id);
            }

            std::unique_lock lock(wait_mutex_);
            wake_.wait_for(lock, safety_.timing_.feedback_timeout, [&] {
                return quitting_ || mode() == SafetyMode::fault || safety_.feedback_ok();
            });
            lock.unlock();
            if (!quitting_ && mode() != SafetyMode::fault && safety_.feedback_ok()) {
                spdlog::info("Initial feedback verified");
                workers_.emplace_back(&RobotHal::monitor_loop, this);
                spdlog::info("Started SafetyMonitor");
                workers_.emplace_back(&RobotHal::control_loop, this);
                spdlog::info("Started ControlLoop");
                if (safety_.transition(SafetyMode::inhibited, SafetyMode::ready)) return true;
            }
        }
    } catch (...) {
        // 异常是编程错误，清理后继续抛给上层按致命处理，不走重试。
        stop();
        throw;
    }
    // 环境性失败（总线打不开、设备自检失败、反馈超时）：不 fault，
    // 清理后停留在 inhibited，让上层周期重试。信号打断时不再告警。
    if (!quitting_) spdlog::warn("HAL initialization failed; staying inhibited");
    stop();
    // stop() 只在 mode()!=fault 时回 inhibited；若 io 线程读失败已触发 fault，这里显式清回 inhibited。
    safety_.set(SafetyMode::inhibited);
    return false;
}

bool RobotHal::permit_run() {
    return safety_.transition(SafetyMode::ready, SafetyMode::running);
}

bool RobotHal::recover() {
    // 回到 fault 之前的模式：running 恢复 running，ready 恢复 ready（不自动升 running）。
    const SafetyMode target =
        prior_mode_ == SafetyMode::running ? SafetyMode::running : SafetyMode::ready;
    if (safety_.transition(SafetyMode::fault, target)) {
        spdlog::warn("HAL recovered from fault, back to {}",
                     target == SafetyMode::running ? "running" : "ready");
        return true;
    }
    return false;
}

bool RobotHal::submit(const std::string& id, Bytes command) {
    std::shared_lock gate(safety_.gate_);
    if (mode() != SafetyMode::running || !devices_.devices_.count(id)) return false;
    commands_.put(id, std::move(command));
    return true;
}

void RobotHal::control_loop() {
    try {
        do {
            // 把这一批拿出来再慢慢检查，提交新指令的线程不用等检查做完。
            auto batch = commands_.take();
            for (auto& [id, command] : batch) {
                // 坏命令/陈旧命令是调用方的问题，只丢弃并告警，不触发 fault：
                // fault 只留给反馈/硬件故障，这样反馈一新鲜就能干净地自动恢复。
                if (!safety_.command_ok(command)) {
                    spdlog::warn("dropping stale command for {}", id);
                    continue;
                }
                if (!devices_.devices_.at(id).driver->accepts(command.data)) {
                    spdlog::warn("dropping rejected command for {}", id);
                    continue;
                }
                std::shared_lock gate(safety_.gate_);
                if (mode() != SafetyMode::running) break;
                std::lock_guard lock(commands_mutex_);
                approved_.insert_or_assign(id, std::move(command));
            }
        } while (!wait_until(Clock::now() + safety_.timing_.control_period));
    } catch (...) {
        fault();
    }
}

void RobotHal::monitor_loop() {
    do {
        if (safety_.feedback_ok()) {
            // 反馈恢复新鲜，且此刻在 fault：自动回到 fault 前的模式（running 或 ready）。
            if (mode() == SafetyMode::fault) recover();
        } else {
            fault();
        }
    } while (!wait_until(Clock::now() + safety_.timing_.monitor_period));
}

void RobotHal::io_loop(const std::string& bus_id, Clock::duration period) {
    try {
        auto tick = Clock::now();
        do {
            for (auto& [id, device] : devices_.devices_) {
                if (device.bus_id != bus_id) continue;
                if (quitting_) break; // fault 不中断读，继续采反馈才能检测恢复。
                Bytes feedback;
                if (!device.driver->read(feedback)) {
                    spdlog::error("Device {} read failed on {}", id, bus_id);
                    // 读失败立刻把该设备反馈标记失效，feedback_ok 马上变 false，
                    // 不靠超时才察觉，避免「上次成功仍新鲜」的误判窗口。
                    auto slot = states_.slots_.find(id);
                    if (slot != states_.slots_.end()) {
                        std::lock_guard lock(slot->second.mutex);
                        slot->second.value.reset();
                    }
                    fault();
                    continue; // 这轮读失败，下轮再试，不退出线程。
                }
                states_.put(id, std::move(feedback));
                if (mode() == SafetyMode::inhibited) {
                    std::lock_guard lock(wait_mutex_);
                    wake_.notify_all();
                }

                // 指令获批后系统仍可能停机。这里再查一次，并持锁到写完，避免检查和写入之间切换状态。
                std::shared_lock gate(safety_.gate_);
                if (mode() != SafetyMode::running) continue;
                decltype(approved_)::node_type next;
                {
                    std::lock_guard lock(commands_mutex_);
                    next = approved_.extract(id);
                }
                if (!next.empty()) {
                    if (!safety_.command_ok(next.mapped())) {
                        // 批准到下发之间命令变陈旧：丢弃，不算故障。
                        spdlog::warn("dropping stale command for {}", id);
                        continue;
                    }
                    if (!device.driver->write(next.mapped().data)) {
                        // 真正写设备失败才是硬件故障。fault() 要独占 gate_，先放开共享锁。
                        gate.unlock();
                        fault();
                        break;
                    }
                }
            }
            // 本轮读写结束后：fault 就把这条总线的设备安全停下（hold 位置），然后继续读反馈等恢复；
            // 恢复后清掉 stopped 标记，让下一次 fault 还能再 safe_stop。
            if (mode() == SafetyMode::fault) {
                for (auto& [id, device] : devices_.devices_)
                    if (device.bus_id == bus_id && !device.stopped) device.stop();
            } else {
                for (auto& [id, device] : devices_.devices_)
                    if (device.bus_id == bus_id) device.stopped = false;
            }
            tick = next_io_tick(tick, period, Clock::now());
        } while (!wait_until(tick));
    } catch (...) {
        fault();
    }
    for (auto& [id, device] : devices_.devices_) {
        if (device.bus_id == bus_id) device.stop();
    }
}

bool RobotHal::stop() noexcept {
    if (!active_) return true;
    {
        std::unique_lock gate(safety_.gate_);
        quitting_ = true;
        if (mode() != SafetyMode::fault) safety_.mode_ = SafetyMode::inhibited;
    }
    {
        std::lock_guard lock(wait_mutex_);
        wake_.notify_all();
    }
    // IO 线程退出前还要借总线让设备安全停下，等它们都回来才能关驱动和总线。
    for (auto& worker : workers_) worker.join();
    workers_.clear();
    bool ok = devices_.close_all();
    buses_.close_all();
    commands_.clear();
    {
        std::lock_guard lock(commands_mutex_);
        approved_.clear();
    }
    if (!ok) fault();
    active_ = false;
    return ok;
}

} // namespace o6n
