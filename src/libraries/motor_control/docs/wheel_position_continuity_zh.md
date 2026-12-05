# 轮关节位置连续性处理说明

## 适用范围

本文记录 RAITDOG 项目针对 JMCU CAN 轮电机编码器角度回绕问题所采用的处理方案。

当前 `raitdog_policy_0901_wheel_slip.yaml` 是轮关节速度控制策略：

- 轮关节动作解释为目标角速度 `dq_des`；
- 轮关节使用 `kp = 0` 和 `kd = 1.0` 的速度阻尼控制；
- 轮关节位置不作为有效的策略观测值；
- 轮关节速度是策略的有效观测值。

虽然当前策略不会使用轮关节位置数值，但 ROS 状态、调试日志、安全保持位置和后续位置策略仍可能使用该数据。因此底层仍必须输出连续的轮关节位置。

## 问题来源

JMCU 反馈帧中的角度字段是 14 位周期编码。项目协议解码后的原始角度约为：

```text
[-12.5, 12.5] rad
```

完整周期由当前协议缩放系数计算得到：

```text
period = 16384 × 0.0015259720441922
       ≈ 25.001525972 rad
```

这是 14 位字段在当前软件解码比例下的**完整量程**，不再代表当前轮电机实际反馈的回绕点。当前实测反馈在约 +π 与 −π 之间回绕，所以实机运行配置把轮子 unwrap 周期设为 2π；如果固件恢复 ±12.5 rad 回绕，再改回约 25.001525972 rad。

轮子正向转动经过回绕点时，原始角度可能表现为：

```text
12.49 → -12.50
```

这不是实际的 `-25 rad` 运动，而是编码器周期回绕。如果直接使用原始差值，会触发反馈连续性检查并丢弃反馈帧。

## 当前实现

### 处理位置

unwrap 位于 `MotorSession::ingestDetailed()`，即：

```text
CAN 帧
  ↓
JmcuProtocol 解码 raw_q
  ↓
MotorSession unwrap
  ↓
连续性检查
  ↓
MotorState.position_rad
```

协议层只负责解码，不保存历史状态。`MotorSession` 为每个电机保存：

```text
raw_last
continuous_position
initialized
```

### unwrap 规则

```text
delta = raw_q - raw_last

delta >  period / 2  → delta -= period
delta < -period / 2  → delta += period

continuous_position += delta
raw_last = raw_q
```

连续性检查使用周期修正后的 `delta`，而不是原始角度差值。

仅当 `wheel_feedback_continuity_enabled: true` 时执行轮位置连续性检查；若检查失败，本次反馈不会更新 `raw_last`、`continuous_position` 或 `MotorState`。`gateway_16axis_bench_test.yaml` 将该开关设为 `true`；`gateway_can2_to_can5_id1_to_4.yaml` 设为 `false`，此时轮位置仍会展开，但异常帧也会被接受并上传。

### 哪些电机启用

`raitdog_can_runtime` 按当前固定 DDS 顺序，对所有 16 个 JMCU 电机启用 unwrap：

```text
12  FR_wheel_joint
13  FL_wheel_joint
14  RR_wheel_joint
15  RL_wheel_joint
```

腿关节 DDS 0–11 使用 `leg_position_wrap_period_rad`（当前为 2π），并用 `can_mapping.yaml` 的位置限位选择启动第一帧对应的唯一圈数；其回绕还要通过 20 rad/s 速度门限及反馈速度一致性检查。轮关节 DDS 12–15 使用独立的 `wheel_position_wrap_period_rad`。轮子的连续性保护仍由 `wheel_feedback_continuity_enabled` 单独控制，关闭时保留 unwrap，但不拒绝轮位置变化。

## 与 RL 策略的接口约定

对于 `raitdog_policy_0901_wheel_slip.yaml`：

```text
ROS 轮关节位置：
    使用 unwrap 后的连续位置

RL 轮关节位置观测：
    ObservationBuilder 固定为 0

RL 轮关节速度观测：
    使用经过符号校正的轮关节角速度

RL 轮关节动作：
    解释为目标角速度

轮关节位置命令：
    0

轮关节 kp：
    0
```

本次修改没有改变策略的输入维度、观测排列、动作尺度或控制模式。

## 复位行为

`MotorSession::resetRuntimeState()` 会同时清理：

```text
raw_last
continuous_position
initialized
```

复位后的第一帧反馈只用于建立新的 unwrap 基准，不产生虚假的位置增量。

当前设计不把累计角度写入 Flash，也不跨 MCU 掉电保存累计圈数。

## 重要边界

本次处理适用于 `raitdog_can_runtime` 使用的 CAN2–CAN5 链路。

如果硬件使用 `unitree_dds` 直连路径，数据来自 Unitree DDS 的 `LowState.motor_state[].q`，不经过本次 `MotorSession`。使用该路径时，需要单独确认 Unitree 提供的 `q` 是否已经是连续角度；不能假定本次 CAN unwrap 会自动覆盖该路径。

## 禁止的替代处理

不要采用以下方式替代底层 unwrap：

```text
关闭 feedback_continuity_enabled
在 ObservationBuilder 中做 modulo 或 unwrap
在 UDP 层重复做角度补偿
未确认电机回绕周期和启动位置分支前，对腿关节无条件 unwrap
把累计角度持续写入 Flash
```

这些做法要么会掩盖真正的反馈异常，要么会造成仿真与实机的接口语义不一致。

## 验证方法

单元测试覆盖：

```text
正向跨圈：12.49 → -12.50
反向跨圈：-12.50 → 12.49
跨圈后的连续小步进
reset 后重新初始化
真正的大幅异常跳变仍被拒绝
```

Windows host 验证命令：

```powershell
cmake --build build/motor_control_host --config Release --target ALL_BUILD
ctest --test-dir build/motor_control_host -C Release --output-on-failure

cmake --build build/codex_raitdog_can_runtime_host --config Release `
  --target raitdog_runtime_safety_tests raitdog_control_cycle_tests raitdog_can_runtime_tests
ctest --test-dir build/codex_raitdog_can_runtime_host -C Release `
  -R 'raitdog_(can_runtime|control_cycle|runtime_safety)_tests' --output-on-failure
```

验收标准：

1. 正常跨越编码器回绕点时，`MotorState.position_rad` 保持连续；
2. 正常跨圈不增加 `discontinuous_feedback`；
3. 真正的快速异常跳变仍被连续性检查拒绝；
4. `raitdog_policy_0901_wheel_slip.yaml` 的 RL 输入接口保持不变。
