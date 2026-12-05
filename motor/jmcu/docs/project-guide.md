# JMCU 电机控制包项目指南

## 1. 这个项目解决什么问题

本项目是一个 C++17 电机通信库，用统一的上层接口完成以下工作：

- 把位置、速度、转矩和增益等物理量编码成 JMCU CAN 帧；
- 持续接收电机反馈，并解析状态、故障和温度；
- 管理使能、失能、命令超时和反馈超时；
- 在 Windows 上使用 Kvaser，在 Linux 上使用 SocketCAN；
- 支持一个 CAN 通道上的多个电机节点。

一句话概括其运行模型：**上层刷新目标，`MotorBus` 以 2 ms 周期发送，接收线程持续收取反馈，`MotorSession` 只在命令新鲜、反馈在线且无故障时允许使能。**

该项目负责“可靠地与电机通信并提供安全的控制接口”，不负责步态规划、关节轨迹生成、动力学控制或操作系统硬实时调度。Windows 版本适合开发和台架验证，但普通用户态 2 ms 循环不能等同于硬实时控制。

## 2. 整体架构

```mermaid
flowchart TB
    App["上层应用 / 关节控制器"]
    Bus["MotorBus<br/>生命周期、线程和统一 API"]
    Session["MotorSession<br/>节点、状态和安全条件"]
    Protocol["JmcuProtocol<br/>物理量与 8 字节 CAN 帧互转"]
    Interface["ICanTransport<br/>跨平台 CAN 抽象接口"]
    Kvaser["KvaserTransport<br/>Windows"]
    SocketCAN["SocketCanTransport<br/>Linux"]
    Mock["MockTransport<br/>单元测试"]
    Device["CAN 总线 / JMCU 电机"]

    App --> Bus
    Bus --> Session
    Session --> Protocol
    Bus --> Interface
    Interface --> Kvaser
    Interface --> SocketCAN
    Interface --> Mock
    Kvaser --> Device
    SocketCAN --> Device
```

各层职责边界如下：

| 层 | 主要职责 | 不负责 |
|---|---|---|
| 应用层 | 生成目标、定期调用 `setCommand()`、决定何时使能 | CAN 位打包和设备驱动 |
| `MotorBus` | 打开/关闭总线、收发线程、并发保护、错误和统计 | 判断具体协议字段含义 |
| `MotorSession` | 保存各节点命令和反馈、路由 CAN ID、执行安全条件 | 访问 Kvaser 或 Linux socket |
| `JmcuProtocol` | 原始字段打包、反馈解包、物理量换算 | 线程、超时和设备生命周期 |
| `ICanTransport` | 提供统一 `open/send/receive/close` 接口 | 电机状态机和控制策略 |

## 3. 目录和文件功能

```text
03 电机控制包/
├─ include/motor_control/    对外公开的头文件和 API
├─ src/core/                 MotorBus、MotorSession 实现
├─ src/protocol/             JMCU 固定 ID 协议编解码
├─ src/transport/            Kvaser 与 SocketCAN 后端
├─ examples/                 可直接运行的监视和控制示例
├─ tests/                    协议、状态机、总线和后端契约测试
├─ docs/                     协议、台架测试、Linux 迁移和本指南
├─ CMakeLists.txt            构建目标和平台开关
├─ CMakePresets.json         公共 Windows/Linux 构建预设
└─ CMakeUserPresets.json     本机 Kvaser SDK 配置，不提交 Git
```

建议首先阅读公开头文件，因为它们就是调用者实际能使用的接口：

- [`can_frame.hpp`](../include/motor_control/can_frame.hpp)：CAN 帧、通道配置和 I/O 状态。
- [`can_transport.hpp`](../include/motor_control/can_transport.hpp)：跨平台传输抽象。
- [`motor_types.hpp`](../include/motor_control/motor_types.hpp)：命令、反馈和节点配置。
- [`jmcu_protocol.hpp`](../include/motor_control/jmcu_protocol.hpp)：协议编解码入口。
- [`motor_session.hpp`](../include/motor_control/motor_session.hpp)：节点状态与安全状态机。
- [`motor_bus.hpp`](../include/motor_control/motor_bus.hpp)：应用通常直接使用的总线级接口。
- [`transport_factory.hpp`](../include/motor_control/transport_factory.hpp)：创建 Kvaser 或 SocketCAN 后端。

## 4. 基础数据类型

### 4.1 CAN 层

`CanFrame` 表示一帧经典 CAN 数据：`id`、`dlc`、8 字节 `data`，以及扩展帧和远程帧标志。本协议只接受：

- 11 位标准帧；
- 数据帧而非远程帧；
- DLC 8；
- 1 Mbps 总线。

`CanConfig` 中，Windows/Kvaser 主要使用 `channel`，Linux/SocketCAN 主要使用 `interface_name`；`bitrate` 当前必须为 `1'000'000`。

`CanIoStatus` 把不同平台的返回结果统一成 `ok`、`timeout`、`closed` 和 `error`。

### 4.2 电机层

`MotorCommand` 是上层下发的物理量：

| 字段 | 含义 |
|---|---|
| `position_rad` | 目标位置，rad |
| `velocity_rad_s` | 目标速度，rad/s |
| `torque_nm` | 前馈转矩，Nm |
| `kp`、`kd` | 位置和速度反馈增益 |

`MotorConfig` 绑定一个逻辑节点号、一个控制 ID 和一个反馈 ID，并设置命令与反馈超时。当前示例节点为：

```cpp
MotorConfig{2, 0x002, 0x006, 20ms, 20ms}
```

同一总线内，节点号和所有控制/反馈 ID 都必须唯一；节点号不能为 0，ID 必须处于标准帧范围 `0x000`～`0x7FF`，两个超时必须大于 0。

`MotorState` 保存解析后的物理量、温度、运行状态和故障信息：

- `valid`：至少成功接收并解析过一次反馈；
- `online`：最近反馈仍处于 `feedback_timeout` 内；
- `received_at`：最近有效反馈的单调时钟时间；
- `motor_temperature_c`：协议原始值为 0 时返回空值，而不是错误显示为 `-40 ℃`；
- `mos_temperature_c`：原始值 0 仍按协议换算为 `-40 ℃`。

具体位布局和换算公式见[固定 ID 协议说明](protocol-notes.md)。

## 5. 三个核心组件

### 5.1 `JmcuProtocol`：只处理协议

实现位于 [`jmcu_protocol.cpp`](../src/protocol/jmcu_protocol.cpp)。主要接口为：

- `packRaw()`：把原始控制字段压入 8 字节；
- `unpackRaw()`：从 8 字节提取原始反馈字段；
- `encodeCommand()`：校验物理量范围并生成标准 CAN 控制帧；
- `decodeFeedback()`：校验帧格式并生成 `MotorState`；
- `makeSafeDisabledFrame()`：生成固定安全失能帧。

安全失能帧为：

```text
ID = 对应节点的 command_id
Data = 1F FF 80 00 00 00 08 00
enable = 0, set_zero = 0
```

所有控制量必须是有限数值且处于协议范围内。超范围或 NaN 会使 `encodeCommand()` 返回空值，不会被静默截断。

### 5.2 `MotorSession`：管理节点和安全条件

实现位于 [`motor_session.cpp`](../src/core/motor_session.cpp)。它不创建线程，也不直接访问硬件，因此可以用确定的时间点进行单元测试。

它为每个节点保存：配置、最近命令、命令更新时间、使能请求、最近反馈和反馈有效标志。主要行为是：

- `addMotor()`：注册节点并建立控制/反馈 ID 路由；
- `setCommand()`：验证并保存新命令，同时刷新命令时间；
- `requestEnable()`：检查命令、反馈和故障后记录使能请求；
- `requestDisable()` / `disableAll()`：撤销使能请求；
- `makeTransmitFrames()`：为每个节点生成本周期控制帧；
- `ingestDetailed()`：解析反馈并路由到对应节点；
- `getState()`：返回状态，并按当前时间重新计算 `online`；
- `resetRuntimeState()`：清除命令、反馈和使能状态，供打开或关闭总线时使用。

### 5.3 `MotorBus`：应用层的主要入口

实现位于 [`motor_bus.cpp`](../src/core/motor_bus.cpp)。它拥有一个 `ICanTransport` 和一个 `MotorSession`，并通过互斥锁保护生命周期、会话数据和错误文本。

典型调用顺序是：

```cpp
MotorBus bus(makeKvaserTransport());
bus.addMotor(MotorConfig{2, 0x002, 0x006, 20ms, 20ms});
bus.open(CanConfig{0, "can0", 1'000'000});

auto state = bus.getState(2);
bus.setCommand(2, command);   // 控制期间要持续刷新
bus.enable(2);                // 仅在安全条件满足后成功

bus.disable(2);
bus.close();
```

`addMotor()` 只能在总线打开前调用。`open()` 成功后启动发送和接收线程；`close()` 可以重复调用，并会在关闭传输前尝试发送最终失能帧。

## 6. 数据怎样流动

```mermaid
sequenceDiagram
    participant App as 上层控制循环
    participant Bus as MotorBus
    participant Session as MotorSession
    participant Protocol as JmcuProtocol
    participant CAN as CAN 后端 / 电机

    App->>Bus: setCommand(node, command)
    Bus->>Session: 保存命令与更新时间
    loop 每 2 ms
        Bus->>Session: makeTransmitFrames(now)
        Session->>Protocol: encodeCommand() 或 makeSafeDisabledFrame()
        Protocol-->>Session: CanFrame
        Session-->>Bus: 各节点发送帧
        Bus->>CAN: send(frame)
    end
    loop 接收线程，单次等待最多 5 ms
        CAN-->>Bus: receive(frame)
        Bus->>Session: ingestDetailed(frame, now)
        Session->>Protocol: decodeFeedback(frame)
        Protocol-->>Session: MotorState
    end
    App->>Bus: getState(node)
    Bus->>Session: getState(node, now)
    Session-->>App: 状态副本
```

发送线程不是等到 `setCommand()` 才发帧，而是始终按 2 ms 周期为每个已注册节点发送一帧。没有安全使能条件时，发送的是安全失能帧。这也是电机上电后能够持续反馈的关键：部分电机需要主机持续发送控制帧才持续回报状态。

接收线程以 5 ms 超时调用后端，不会因为暂时没有数据永久阻塞。接收到的帧会被分类为有效反馈、未知 ID 或格式错误，并反映在 `MotorBusStatistics` 中。

## 7. 使能与安全机制

“使能电机”表示允许驱动器依据位置、速度、转矩和增益目标输出力矩。它不是简单的“电机上电”，因此必须在机械安全、反馈正常且目标合理时执行。

```mermaid
flowchart TD
    Start["总线打开或重新连接"] --> Reset["清除旧命令、旧反馈和使能请求"]
    Reset --> Disabled["周期发送安全失能帧"]
    Disabled --> Command{"存在新鲜且合法的命令？"}
    Command -- 否 --> Disabled
    Command -- 是 --> Feedback{"反馈新鲜、在线且已解析？"}
    Feedback -- 否 --> Disabled
    Feedback -- 是 --> Fault{"error_code 和 error_rank 都为 0？"}
    Fault -- 否 --> Disabled
    Fault -- 是 --> Explicit{"应用显式调用 enable()？"}
    Explicit -- 否 --> Disabled
    Explicit -- 是 --> Enabled["发送 enable=1 的控制帧"]
    Enabled --> Watchdog{"命令或反馈超时，或出现故障？"}
    Watchdog -- 否 --> Enabled
    Watchdog -- 是 --> Reenable["撤销使能请求"]
    Reenable --> Disabled
```

关键规则：

1. **启动默认失能**：仅打开 CAN 不会使能电机。
2. **必须先有命令和反馈**：`enable()` 之前既要调用 `setCommand()`，也要收到新鲜、无故障反馈。
3. **命令看门狗**：默认 20 ms 未刷新命令，下一发送周期自动改发失能帧。
4. **反馈看门狗**：默认 20 ms 未收到有效反馈，`online=false`，并自动失能。
5. **故障失能**：反馈中的 `error_code` 或 `error_rank` 非零时撤销使能。
6. **不自动恢复使能**：超时或故障消失后，应用仍须重新写入命令并显式调用 `enable()`。
7. **重连清状态**：`open()` 和 `close()` 都会清除旧运行状态，防止沿用上次连接的目标或反馈。
8. **关闭前失能**：`close()` 停止发送线程后，尝试为每个节点发送最终安全失能帧，再关闭 CAN 后端。

注意：软件保护不能替代急停、动力电源切断、机械限位和正确的台架固定。

## 8. 三种 CAN 后端

| 后端 | 用途 | 选择参数 | 当前验证状态 |
|---|---|---|---|
| Kvaser | Windows 开发与真实电机台架 | `CanConfig.channel` | 已在 Windows 构建，契约测试和台架通信已验证 |
| SocketCAN | Linux 开发板和最终部署 | `CanConfig.interface_name` | 源码和测试入口已完成，仍需在 Linux/目标板最终编译及实机验证 |
| Mock | 无硬件单元测试 | 测试代码直接注入帧 | Windows 自动化测试已验证 |

`ICanTransport` 的公共契约只有 `open()`、`send()`、`receive()`、`close()`、`isOpen()`、`lastError()` 和统计接口，因此协议与上层控制代码无需知道底层平台。

Kvaser 后端封装 CANlib；SocketCAN 后端封装 Linux 原生 CAN raw socket，并用唤醒管道确保 `close()` 能中止等待中的接收。Mock 后端位于 [`mock_transport.hpp`](../tests/mock_transport.hpp)，它记录发送帧并允许测试主动注入反馈。

## 9. 三个示例程序

### 9.1 Windows 只监视：`monitor_motor`

源码：[`monitor_motor.cpp`](../examples/monitor_motor.cpp)

```powershell
.\build\windows-kvaser-debug\monitor_motor.exe 0
```

参数 `0` 表示 Kvaser 的第 0 号 CAN 通道。程序注册节点 2，周期发送 ID `0x002` 的安全失能帧，同时读取 ID `0x006` 并每 100 ms 打印一次状态。它从不调用 `enable()`，是第一次接电时应优先使用的低风险程序。

### 9.2 Windows 低增益控制：`control_motor`

源码：[`control_motor.cpp`](../examples/control_motor.cpp)

```powershell
.\build\windows-kvaser-debug\control_motor.exe 0 --i-understand-motor-will-move
```

该程序具有明确的运动风险，必须输入完整安全确认参数。它最多等待 5 秒获取在线、无故障反馈，然后把**当前反馈位置**作为目标，以 `kp=1.0`、`kd=0.1` 低增益使能，并每 5 ms 刷新命令。按 Enter 后失能并退出。

只有在电机可靠固定、急停可用、只监视测试完全正常后才能运行。不要把“当前角度”替换为未经确认的绝对零位。

### 9.3 Linux 只监视：SocketCAN `monitor_motor`

源码：[`monitor_motor_socketcan.cpp`](../examples/monitor_motor_socketcan.cpp)

```bash
./build/linux-debug/monitor_motor can0
```

参数是 SocketCAN 接口名，例如 `can0` 或 `vcan0`。其上层行为与 Windows 监视程序相同，只替换了传输工厂。真实接口的 1 Mbps 波特率要在运行程序前由 Linux 系统配置。

完整台架步骤见 [Windows + Kvaser 台架测试](windows-kvaser-test.md)，Linux 配置和 `vcan` 测试见 [SocketCAN 迁移与测试](linux-socketcan-test.md)。

## 10. 构建、测试和调试

### 10.1 Windows + Kvaser

在 VSCode 中选择 `windows-kvaser-debug` 预设，或在已配置 MSVC 环境的终端运行：

```powershell
cmake --preset windows-kvaser-debug
cmake --build --preset windows-kvaser-debug
ctest --preset windows-kvaser-debug --output-on-failure
```

`windows-kvaser-debug` 来自本机的 `CMakeUserPresets.json`，它继承公共 Windows 预设并提供 Kvaser 头文件与 `canlib32.lib` 路径。该文件不提交 Git，换电脑时应以 `CMakeUserPresets.example.json` 为模板重新配置。

当前 Windows 测试包括：

- `smoke`：基础类型和链接冒烟测试；
- `protocol`：位布局、黄金向量、物理量和温度换算；
- `motor_session`：节点校验、超时、使能和故障状态机；
- `motor_bus`：线程、初始失能、收发、关闭和异常处理；
- `kvaser_contract`：Kvaser 后端满足 `ICanTransport` 接口。

### 10.2 Linux + SocketCAN

```bash
cmake --preset linux-debug
cmake --build --preset linux-debug
ctest --preset linux-debug --output-on-failure
```

Linux 会启用 SocketCAN 后端及其契约测试。当前项目已经在 Windows 完成功能验证，但尚未在 Linux 工具链和机器狗目标板完成最终验证；部署前必须执行上述构建、`vcan` 软件链路测试和真实 CAN 台架测试。

### 10.3 常见问题定位

| 现象 | 优先检查 |
|---|---|
| `open()` 失败 | `lastError()`、Kvaser 通道号、SDK/DLL、SocketCAN 接口状态 |
| 只有上电瞬间一帧反馈 | 是否持续发送 2 ms 安全帧、控制 ID 是否正确、波特率和终端电阻 |
| 有 Tx 没有 Rx | CAN_H/CAN_L、共地、1 Mbps、反馈 ID、另一软件是否占用通道 |
| `enable()` 返回 `false` | 是否已有合法命令、反馈是否 `valid && online`、故障码是否为 0 |
| 使能后马上失能 | 应用是否在 20 ms 内持续刷新命令、反馈是否连续 |
| 温度显示 `unavailable` | 电机温度原始值 0 按协议表示不可用，这是预期行为 |
| 后台线程停止 | 查看 `lastError()`、`statistics().transport_errors` 和 `worker_exceptions` |
| 收到数据但不更新节点 | 检查 `unknown_frames`、`malformed_frames`、反馈 ID 和 DLC |

## 11. 推荐阅读顺序

如果希望快速掌握项目，建议按以下顺序阅读：

1. 本文第 1、2、6、7 节，先理解整体运行和安全规则。
2. [`monitor_motor.cpp`](../examples/monitor_motor.cpp)，观察最小完整调用流程。
3. [`motor_types.hpp`](../include/motor_control/motor_types.hpp) 和 [`motor_bus.hpp`](../include/motor_control/motor_bus.hpp)，理解上层 API。
4. [`motor_session.cpp`](../src/core/motor_session.cpp)，重点阅读使能条件和两个看门狗。
5. [`jmcu_protocol.cpp`](../src/protocol/jmcu_protocol.cpp) 与[协议说明](protocol-notes.md)，理解位打包和物理量换算。
6. [`motor_bus.cpp`](../src/core/motor_bus.cpp)，理解两个工作线程和关闭顺序。
7. 两个平台的 transport，实现真正的硬件 I/O。
8. [`test_protocol.cpp`](../tests/test_protocol.cpp)、[`test_motor_session.cpp`](../tests/test_motor_session.cpp) 和 [`test_motor_bus.cpp`](../tests/test_motor_bus.cpp)，通过断言确认设计边界。

## 12. 后续怎样扩展

### 增加更多电机

为每台电机准备唯一的节点号、控制 ID 和反馈 ID，在 `open()` 前多次调用 `addMotor()`。上层分别按节点调用 `setCommand()`、`enable()` 和 `getState()`。发送线程每 2 ms 为每个已注册节点生成一帧，因此增加节点后要重新评估总线负载和控制周期。

### 增加新的 CAN 适配器

实现一个继承 `ICanTransport` 的类，并补充对应工厂函数。新后端必须统一处理标准帧、DLC 8、超时、关闭时唤醒接收以及错误文本；随后仿照 Kvaser/SocketCAN 契约测试验证接口关系。协议、状态机和上层 API 无需改动。

### 接入机器狗上层控制

建议在本库之上再封装“关节组”或“腿”的接口，由上层完成关节名称到节点号的映射、轨迹插值和控制模式管理。本库继续只接收单个电机的 `MotorCommand` 并返回 `MotorState`，这样通信层不会与步态算法耦合。

真正部署到开发板时，应重点补充：Linux 实机构建测试、调度延迟测量、总线负载测试、急停联动、掉电/断线测试和多电机同步验证。

## 13. 相关文档

- [项目 README](../README.md)
- [JMCU 固定 ID 协议说明](protocol-notes.md)
- [Windows + Kvaser 台架测试](windows-kvaser-test.md)
- [Linux SocketCAN 迁移与测试](linux-socketcan-test.md)
