# O6N HalBridge

## 功能

- **DDS 订阅命令**：订阅 `/MotionControl/DeviceCommand`，接收舵机/屏幕/电机目标指令。
- **DDS 发布状态**：以 200Hz 发布 `/RobotState`（舵机位置/速度、IMU、眼睛、电机预留字段、安全状态）。
- **设备驱动**：完成各设备信息读取与目标位置命令下发。
- **自主初始化 + 就绪上报**：开机自检，通过后进入 `ready`，经 `permit_run` 授权后进入 `running`。
- **新鲜度检查 + 安全门控**：运行时实时检查各设备数据新鲜度，断连自动切到 `fault` 并安全停机；反馈恢复后**自动自愈**，回到断连前的模式。

关键原则：**故障不退出进程**。fault 只切 `safety_mode=3`，worker 线程继续读反馈、继续发状态，让上层知道「HAL 故障了但还活着」。

## 架构

![O6N HAL Bridge 架构图](docs/O6N-HAL-Bridge.png)

五层分层，自下而上：

| 层 | 位置 | 职责 |
|---|---|---|
| 驱动层 | `include/bus/`、`include/device/` | 总线收发、设备协议（`IBus`/`IDevice` 抽象） |
| 管理器层 | `include/o6n/`、`src/*.cpp` | 五个管理器 |
| HAL 层 | `robot_hal.*` | 组合管理器，管线程生命周期 + 安全状态机 |
| DDS 层 | `src/dds/` | 收发套普通结构体，与 Cyclone 生成类型解耦 |
| 应用层 | `apps/` | 主程序 + 调试 CLI |

五个管理器：

| 管理器 | 职责 |
|---|---|
| `BusManager` | 总线注册、`open_all`（失败回滚）、`close_all` |
| `DeviceManager` | 设备注册、自检、`safe_stop`/`close` |
| `StateStore` | 每设备一 slot 一 mutex，IO 线程写、其余只读 |
| `CommandStore` | 单锁覆盖式命令仓库，`put` 覆盖、`take` 整批取走 |
| `SafetyManager` | 状态机 + 门控 + `feedback_ok`/`command_ok` |

安全状态机：

```
inhibited(0) → ready(1) → running(2)   （下发命令需 permit_run 到 running）
                    fault(3) ← 从 ready/running 进入，可自动恢复
```

线程模型：

| 线程 | 周期 | 职责 |
|---|---|---|
| IO 线程 ×N | 每总线（uart3=120Hz / usb1=10Hz） | 读反馈 → StateStore；取获批命令 → 下发 |
| ControlLoop | 10ms | 从命令仓库取批 → 风控 → 放行 |
| SafetyMonitor | 5ms | 检查 `feedback_ok()`，触发 fault / 自动 recover |
| DDS 发布 | 5ms（200Hz） | 填状态 → 发布 `/RobotState` |
| DDS 回调 | 按消息到达 | 订阅 → 校验 → `submit` |

## 目录

```
apps/     应用层（hal_bridge 主程序、dds_command_pub/dds_state_sub 验证 CLI、eyes_led_ctl、uart3_monitor）
cmake/    交叉编译工具链（o6n-aarch64.cmake）
configs/  YAML 配置（o6n.yaml、eyes_led.yaml）
docs/     架构设计、交接文档、硬件接线
idl/      DDS 消息定义（DeviceCommand.idl、RobotState.idl）
include/  头文件（bus/、device/、o6n/）
src/      实现（bus/、device/、各管理器）
tests/    冒烟/单元测试
```
