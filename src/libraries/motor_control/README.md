# motor_control

> RAITDOG 使用本库作为 JMCU CAN 帧编解码和 SocketCAN 基础层；正式整机运行由 RK3588 的 `raitdog_rt_gateway` 管理。本包的示例可能直接使能电机，不应与网关同时使用同一 CAN 总线。

## 结构、原理与安全

`jmcu_protocol.*` 在物理量与 JMCU CAN 帧之间编解码；`motor_session.*` 管理单轴反馈新鲜度、使能/失能与连续性；`motor_bus.*` 管理一组 session 和批量命令；`socketcan_transport.*`、`kvaser_transport.*` 是 Linux/Windows I/O 后端；公开头文件定义命令、状态、CAN frame 和 transport factory。测试分别覆盖协议、session、bus、SocketCAN/Kvaser 契约。

示例中的 monitor 不主动 enable，但 zero/control/trajectory 等示例可能写控制帧。它们的节点 ID、限位只是示例配置；真实整机不得复制示例数值，而应使用网关的 can_mapping.yaml。命令或反馈过期、编码失败、反馈故障时 session 会走失能路径，但软件仍不能替代硬件急停。

RAITDOG 电机通信基础库，封装 JMCU CAN 协议、SocketCAN 传输、周期收发和单电机安全状态。它不依赖 ROS 2，供 `raitdog_rt_gateway` 调用；通常不直接运行本库。

## 职责

- 将位置、速度、力矩、Kp、Kd 编码为 JMCU 标准 CAN 数据帧。
- 解析电机反馈中的位置、速度、估计力矩、温度和故障码。
- 管理每条 CAN 总线上的多个电机及 2 ms 周期发送。
- 对命令、反馈分别执行超时检查，默认 20 ms。
- 提供启动失能、显式使能、故障/超时自动失能和关闭时安全帧。

## 目录与主要接口

- `include/motor_control/motor_bus.hpp`：`MotorBus`，一条 CAN 总线的生命周期和控制接口。
- `include/motor_control/motor_types.hpp`：`MotorConfig`、`MotorCommand`、`MotorState`。
- `include/motor_control/transport_factory.hpp`：Linux 使用 `makeSocketCanTransport()`。
- `src/protocol/jmcu_protocol.cpp`：JMCU 协议字段换算与编解码。

`MotorCommand` 和 `MotorState` 均使用电机轴单位：rad、rad/s、Nm。当前 RAITDOG 已确认电机轴与关节轴一致，桥接层不再重复做符号或零偏变换。

## 安全行为

- 打开总线后，电机保持失能；必须先有新鲜、无故障反馈，再写入新鲜命令并调用 `enable()`。
- 命令、反馈过期，编码失败，或反馈带故障码时，下一帧自动变为失能帧。
- `setCommands()` 是一批原子更新：空批、未知节点、非法数值或重复节点会整体拒绝。
- 关闭总线前会发送失能帧。应用层仍应提供独立急停与电源安全措施。

## 已知问题：反馈位置偶发突变

在单模组补偿测试中发现，电机 `0x005` 反馈偶尔会出现单帧位置突变。例如原始 CAN 帧曾出现：

```text
正常帧：017AC9F61F4812A6
异常帧：01790DF59F4012A6
恢复帧：017AC9F55F3812A6
```

异常位置约在 2 ms 后恢复，且反馈速度没有对应的大幅变化，因此不能认为是输出轴真实发生了同样的机械跳变。
`candump` 原始帧和程序 CSV 的位置变化一致，说明异常已经存在于电脑接收之前。当前仍需电机工程师协助确认：

- 是否有其他设备使用相同的反馈 CAN ID；
- 电机固件的角度字段编码是否与当前 JMCU 解码一致；
- 编码器读取、零位校准、供电和编码器线缆是否在运动/负载下出现异常；
- 电机控制器是否有可升级的反馈或编码器固件。

当前 `MotorSession::ingestDetailed()` 对反馈位置执行连续性检查。`MotorConfig::feedback_continuity_enabled`
默认开启；单模组辨识程序可以用 `--no-feedback-continuity` 临时关闭。默认允许反馈速度为 `20 rad/s`，并额外保留
`0.1 rad` 位置裕量。异常帧会被拒绝，继续使用上一帧有效的完整 `MotorState`，且不会刷新
`received_at`。首次拒帧后冻结本次允许增量，短暂异常恢复时继续更新；持续异常从首次拒帧起达到
`position_discontinuity_timeout`（默认 50 ms）后锁存 `position_feedback_fault`，阻止发送使能帧和重新使能。
状态轮询/发送也会检查期限，因此异常后断流仍触发。显式 `resetRuntimeState()` 才清除会话锁存。
原部署工程的实机网关对腿关节启用 2π 位置展开和连续性保护，第一帧按配置位置限位确定圈数。轮关节使用独立回绕周期，详见 [轮关节位置连续性说明](docs/wheel_position_continuity_zh.md)。

被拒绝的帧会计入 `MotorBusStatistics::discontinuous_feedback`。单模组辨识和补偿测试会在终端及
`metadata.json` 中记录 `discontinuous_feedback_frames`，因此该临时保护不会掩盖问题。

诊断原始数据保存在：

```text
src/tools/raitdog_parameter_identification/data/single_module/raw/motor_01_feedback_diagnosis_low_01/
src/tools/raitdog_parameter_identification/data/single_module/raw/motor_01_feedback_diagnosis_large_01/
```

在该问题由电机侧确认并修复前，不应使用包含反馈突变的原始数据进行摩擦参数辨识。

## Linux 构建与测试

在工作区根目录执行：

```bash
colcon build --packages-select motor_control
ctest --test-dir build/motor_control --output-on-failure
```

Linux 默认启用 SocketCAN 后端。该命令验证协议、会话、批量命令和 SocketCAN 契约，不会连接真实 CAN 设备。

## 最小使用示例

```cpp
using namespace std::chrono_literals;
motor_control::MotorBus bus(motor_control::makeSocketCanTransport());
bus.addMotor({.node = 1, .command_id = 0x001, .feedback_id = 0x005,
              .command_timeout = 20ms, .feedback_timeout = 20ms});
bus.open({.interface_name = "can0", .bitrate = 1'000'000, .transmit_period = 2ms});
```

真实 CAN ID、节点 ID 和限位必须来自实际电机协议；上例数值仅说明接口，不能直接用于实机。

## Examples 用法

示例程序只在启用对应 CAN 后端时构建。先构建本包：

```bash
colcon build --packages-select motor_control \
  --cmake-args -DMOTOR_CONTROL_ENABLE_SOCKETCAN=ON
```

所有示例都会在退出时发送失能帧，但运行实机前仍应确认 CAN 接口、节点号、ID 映射和机械活动范围。下面的命令均从工作区根目录执行。

### `monitor_motor_socketcan`（Linux / SocketCAN）

监视 SocketCAN 接口上的反馈，不调用 `enable()`，因此不会主动驱动电机。程序先监视节点 1，收到有效反馈后等待回车，再监视节点 1–4：

```bash
./build/motor_control/monitor_motor can0
```

程序参数是 SocketCAN 接口名，例如 `can0` 或 `vcan0`。当前示例使用 1 Mbps，并使用包内的四电机测试 ID 配置。

### `zero_position_motor`（Linux / SocketCAN）

控制节点 1–4 回到关节位置 `0 rad`，固定使用 `kp=80`、`kd=0`、速度目标 `0 rad/s` 和前馈力矩 `0 Nm`。命令 ID 为 `0x001–0x004`，反馈 ID 为 `0x005–0x008`，接口固定为 `can0`：

```bash
./build/motor_control/zero_position_motor
```

程序会先等待四个电机均有新鲜、在线且无故障反馈，再统一使能；按 `Ctrl+C` 后退出并失能全部电机。运行前必须先在系统中配置并启用 `can0`。

### `monitor_motor`（Windows / Kvaser）

监视 Kvaser 通道上的节点 2 反馈，不调用 `enable()`。参数为从 0 开始的 Kvaser 通道号：

```text
monitor_motor.exe <Kvaser channel>
```

例如：

```bash
./build/motor_control/monitor_motor.exe 0
```

该示例固定使用节点 2、命令 ID `0x002`、反馈 ID `0x006` 和 1 Mbps。

### `control_motor`（Windows / Kvaser）

控制 Kvaser 通道上的节点 2。必须提供安全确认参数，否则程序不会打开 CAN 通道。标准保持当前位置用法为：

```text
control_motor.exe <Kvaser channel> <kp> <kd> <torque_ff_nm> \
  --i-understand-motor-will-move
```

增加往复轨迹测试：

```text
control_motor.exe <Kvaser channel> <kp> <kd> <torque_ff_nm> \
  --trajectory --i-understand-motor-will-move
```

例如：

```bash
./build/motor_control/control_motor.exe 0 80 0 0 \
  --i-understand-motor-will-move
```

其中 `kp` 范围为 `0–500`，`kd` 范围为 `0–127`，前馈力矩范围为 `-200–199.9 Nm`。程序固定控制节点 2，启动时会等待最多 5 秒的新鲜、无故障反馈；按 `Ctrl+C` 会停止控制并失能电机。

实机 Kvaser/JMCU CAN 的启动、时序、ID 映射和故障判断，参见
[CAN 调试手册](docs/can_motor_socketcan_troubleshooting_zh.md)。

## 与上层的关系

`raitdog_rt_gateway` 负责把 UDP 指令转换成 `MotorCommand`，并向本库注册 16 个真实电机。本库不发布 DDS、不处理 IMU/接触力/里程计，也不管理 ROS 2 控制器。

轮关节编码器回绕、连续位置处理以及与当前 RL 轮速策略的接口约定，参见
[轮关节位置连续性处理说明](docs/wheel_position_continuity_zh.md)。
