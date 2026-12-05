# Windows + Kvaser 电机测试

本文说明如何在 Windows 上使用 Kvaser 接口测试当前的 JMCU 关节电机。当前配置固定为：

- Kvaser CAN 通道：由命令行参数指定，通道号从 `0` 开始
- 经典 CAN、标准帧、`1 Mbps`
- 电机节点：`2`
- 控制帧 ID：`0x002`
- 反馈帧 ID：`0x006`
- CAN 命令发送周期：`2 ms`
- 命令与反馈超时：`20 ms`

## 1. 测试前检查

- 固定关节和负载，确保意外运动不会伤人或碰撞机械结构。
- 急停或动力电源开关必须触手可及。
- 检查 `CAN_H`、`CAN_L`、共地以及总线两端的 `120 Ω` 终端电阻。
- 测试前关闭 BUSMASTER 等可能操作同一 Kvaser 通道的软件。
- 确认电机运动范围内没有机械限位、线束拉扯或人员停留。

## 2. 构建程序

建议在 **x64 Native Tools Command Prompt for VS 2022** 中进入项目目录，然后执行：

```powershell
cmake --preset windows-kvaser-debug
cmake --build --preset windows-kvaser-debug
ctest --preset windows-kvaser-debug --output-on-failure
```

首次配置时，CMake 会自动下载固定版本的 GLFW、Dear ImGui 和 ImPlot，
用于 `control_motor.exe` 的实时反馈转矩曲线。依赖缓存在：

```text
%LOCALAPPDATA%\motor-control-cmake-deps
```

如果普通 PowerShell 中出现无法找到 `<chrono>` 等 C++ 标准头文件，应改用上述 VS 2022 开发者命令行，或者先加载 Visual Studio 开发环境。

## 3. 只监视反馈，不使能电机

```powershell
.\build\windows-kvaser-debug\monitor_motor.exe 0
```

其中 `0` 是 Kvaser 通道号。该程序不会调用电机使能，而是周期发送安全失能帧并读取反馈。终端每 `100 ms` 显示一次状态；这只是打印周期，不影响底层 `2 ms` CAN 发送周期。

正常现象：

- `online=1`
- `error=0`
- `rank=0`
- 位置、速度、转矩持续更新
- 无效的电机温度编码显示为 `unavailable`，而不是错误的 `-40 C`

建议连续观察至少 10 秒。如果 `online` 在 `0` 和 `1` 之间跳变、反馈中断或出现故障码，不得继续使能测试。按 `Ctrl+C` 安全退出。

## 4. 保持当前位置

只有监视测试完全正常、机械结构安全时才运行：

```powershell
.\build\windows-kvaser-debug\control_motor.exe 0 2.0 0.1 0.0 --i-understand-motor-will-move
```

参数依次为：

1. Kvaser 通道号
2. `Kp`
3. `Kd`
4. `torque_ff_nm`：前馈转矩，单位为 `Nm`，可为正或负
5. 电机运动安全确认参数

程序读取新鲜且无故障的反馈，以使能时的实际位置作为目标位置，并令目标速度为零。允许输入范围为：

- `0 <= Kp <= 500`
- `0 <= Kd <= 127`
- `-200 <= torque_ff_nm <= 199.9`

前馈转矩会在每个控制周期直接与位置/速度控制项叠加。它可以用于补偿重力或做转矩调试，也可能直接造成关节运动；第一次请从 `0.0` 或很小的绝对值开始。

收到有效反馈后，程序会先打开 `Motor Feedback Torque` 实时曲线窗口，再使能电机。横轴上限自适应为当前最新有效反馈时间；超过 10 秒后，横轴滚动显示最近 10 秒。纵轴为反馈转矩（Nm）。绘图使用独立线程，不改变底层 CAN 发送周期。

按 Enter 或关闭曲线窗口后，程序发送失能命令并退出。首次测试应从较小增益开始；每次只调整一个参数。出现异常运动、异响、过热、反馈超时或故障码时，应立即按 Enter，并在必要时切断动力电源。

## 5. 慢速往复轨迹

需要测试关节运动时增加 `--trajectory`：

```powershell
.\build\windows-kvaser-debug\control_motor.exe 0 2.0 0.1 0.0 --trajectory --i-understand-motor-will-move
```

轨迹模式以使能时的位置为起点，在以下范围内往复：

```text
起始位置 → 起始位置 - 0.2 rad → 起始位置
```

轨迹采用余弦曲线，单程 `4 s`，完整周期 `8 s`。程序同时发送与位置轨迹匹配的解析目标速度，因此：

- 起点和两个换向点的目标速度均为零；
- 中途最大目标速度约为 `0.0785 rad/s`；
- `Kd` 作用于目标速度与实际速度之间的误差。

终端每 `100 ms` 打印一次：

- `target_pos`：目标位置
- `pos`：实际位置
- `position_error`：位置误差
- `target_vel`：目标速度
- `vel`：实际速度
- `velocity_error`：速度误差
- `torque`：电机反馈转矩
- 温度、状态和故障信息

首次轨迹测试应支撑或悬吊负载，并确认负方向至少有 `0.2 rad` 的安全机械行程。负载引起的位置跟踪误差属于后续上层控制、重力补偿和前馈控制问题，本示例只验证通信、状态反馈和基本位置/速度轨迹接口。

## 6. 程序的自动安全停止

出现以下任一情况时，`control_motor.exe` 会退出控制循环并请求失能：

- 没有收到有效反馈；
- 反馈超过 `20 ms`，`online=0`；
- 电机错误码或错误等级非零；
- 控制命令超出协议范围或被拒绝。

软件失能不能替代机械防护、急停和动力电源切断装置。

如果曲线窗口初始化失败，程序不会使能电机。
