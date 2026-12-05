# JMCU 轮电机周期角度展开与连续性检查

## 目的与范围

本文记录项目中如何把 JMCU CAN 反馈里的 14 位周期角度，转换为上层可使用的连续关节角度，并说明实现时的顺序、状态维护和验证方式，供后续其他周期编码器接入时参考。

本文对应 `motor_control` 的 JMCU CAN 路径，不适用于 Unitree DDS 直连路径。DDS 路径不经过 `JmcuProtocol` 或 `MotorSession`，不能认为会自动执行本文的 unwrap。

## 数据流

```text
8-byte JMCU CAN feedback
  → JmcuProtocol::unpackRaw(): 提取 angle 原始整数
  → JmcuProtocol::decodeFeedback(): 原始值缩放为周期弧度
  → MotorSession::ingestDetailed(): 对配置为 unwrap 的腿、轮电机展开角度
  → 若启用位置保护，用展开后的增量做反馈连续性检查
  → 接受后保存 MotorState.position_rad 和 unwrap 基准
  → MotorBus / RaitdogCanRuntime 将 MotorState.position_rad 提供给上层
```

解码与 unwrap 是两个不同阶段：协议类只做单帧字段解析和单位换算，不保存跨帧历史；`MotorSession` 才持有跨帧状态并恢复整圈累计量。

## 第一步：解码单帧 14 位角度

`JmcuProtocol::unpackRaw()` 从反馈帧的 `data[1]` 和 `data[2]` 提取 14 位 `angle`：

```cpp
angle = (uint16_t(data[1]) << 6) | (data[2] >> 2);
```

`JmcuProtocol::decodeFeedback()` 再用协议偏置和比例换算为弧度：

```text
raw_q = -12.5 + angle × 0.0015259720441922 rad
```

按当前软件解码比例计算，14 位字段的完整量程约为：

```text
P = 16384 × 0.0015259720441922
  ≈ 25.001525972 rad
```

这不保证电机一定用满字段量程才回绕。当前 JMCU 腿、轮电机原始反馈都在 ±π 回绕，因此腿、轮配置分别设为 2π。此处解出的单帧位置仍不是多圈连续位置。偏置、比例和位域布局集中在 `src/protocol/jmcu_protocol.cpp`；如换电机协议，应按该协议重新确认位宽、符号、量程、零点和单位，不能照搬这些常数。

## 第二步：轮电机 unwrap，按配置做连续性检查

`raitdog_can_runtime` 对全部电机启用 `position_unwrap_enabled`。腿关节 DDS 0–11 使用 `leg_position_wrap_period_rad`，当前为 2π；反馈连续性检查始终开启，速度上限为 20 rad/s，并检查跨界位置与反馈速度的一致性。腿关节第一帧按 `can_mapping.yaml` 的位置范围选择唯一等效角度，找不到唯一分支时锁存位置故障。轮关节 DDS 12–15 使用独立的 `wheel_position_wrap_period_rad`，其 `feedback_continuity_enabled` 由 `wheel_feedback_continuity_enabled` 决定。`gateway_16axis_bench_test.yaml` 开启轮位置检查，`gateway_can2_to_can5_id1_to_4.yaml` 关闭检查但保留 2π unwrap。轮子的最大反馈速度沿用 `can_mapping.yaml` 对应电机的 `limits.velocity_max`（当前为 100 rad/s），位置余量默认 0.1 rad。开启轮位置检查后，故障时限由 `wheel_position_discontinuity_timeout_ms` 决定；腿关节仍使用 `position_discontinuity_timeout_ms`。

每个启用 unwrap 的电机独立保存三项运行时状态：

```text
raw_last             上一帧已接受的周期角度
continuous_position  上一帧已接受的连续角度
initialized          是否已有 unwrap 基准
```

收到新帧时先计算相邻原始角度差，并选取最近的周期等价差值：

```text
delta = raw_q - raw_last

若 delta >  P/2：delta -= P
若 delta < -P/2：delta += P

candidate = continuous_position + delta
```

例如当前正向跨过回绕边界时，周期角可能从接近 `+π` 跳到接近 `-π`。直接相减会得到接近 `-2π` 的假跳变；减去一个周期后，`delta` 变成很小的正增量，累计角继续平滑增加。反向跨界同理。未来若电机固件改为 ±12.5 rad 回绕，应把对应关节周期改为约 25.001525972 rad。

轮关节第一帧没有历史可比较，因此以该帧解码角建立本次运行的累计基准；不会恢复启动前转过的圈数，也不会跨进程/掉电保存累计圈数。腿关节使用配置的位置范围，为第一帧选择唯一的周期等效角度，避免重启后因落在 ±π 的另一侧而给 Orin 一个相差 2π 的关节角。

该最近周期差算法隐含一个前提：两帧之间真实转角小于半个编码周期，否则仅凭周期角无法判定实际转了哪一圈。轮电机连续性配置会校验 `v_max × position_discontinuity_timeout + margin < P/2`。并且，轮反馈距上一帧已接受数据达到连续性阈值仍没有新帧时，会锁存位置故障；返回帧不会再被用来猜测圈数。若实际系统需要更长反馈间隔，应使用可靠速度积分或多圈编码器，并重新评估歧义保护，不能只靠 nearest-wrap 推断。

## 第三步：用展开后的增量做连续性检查

这一步是在判断：**根据两帧的时间间隔和允许的最大转速，电机有没有可能在这段时间内转过当前这么大的角度？**

检查必须使用 unwrap 修正后的 `delta`，不能使用跨编码器边界时未经修正的 `raw_q - raw_last`。例如跨边界的原始差值可能接近整圈；先 unwrap 后得到的小增量才代表相邻反馈之间估计的实际转角。

公式中的量如下：

```text
delta = 本帧展开后的角度 - 上一帧已接受的连续角度                 [rad]
dt = 本帧与上一帧已接受反馈的时间间隔                           [s]
v_max = max_feedback_velocity_rad_s，配置允许的最大反馈速度       [rad/s]
margin = feedback_position_margin_rad，额外的位置容差             [rad]
allowed_delta = v_max × dt + margin                               [rad]
```

`v_max × dt` 是按最大允许速度估算的这段时间内最大转角；`margin` 用来容纳量化误差、时序抖动等小误差。因为方向可能为正或负，所以比较的是 `abs(delta)`，即增量的绝对值。

**只有同时满足以下条件时，当前实现才执行这项门控：**

- `feedback_continuity_enabled` 为 `true`；
- 电机此前已经接收过有效反馈；
- 首帧建立基准后，所有后续反馈均检查，时间增量取非负值且最多为 `position_discontinuity_timeout`。

首次拒帧后冻结本次允许增量。单帧尖峰后的下一帧若在待判定窗口内回到首帧门限内，或与可信位置和反馈速度预测的轨迹相符，可立即恢复。若轮异常持续超过该窗口，则必须连续两帧与从可信位置积分得到的速度轨迹相符才恢复；匹配误差受位置余量和编码器分辨率约束，不能靠时间扩大允许偏移。持续异常达到默认50 ms后锁存位置故障。反馈间隔超过 `feedback_timeout` 也不会跳过门控。

**数值例子（2 ms反馈间隔）：** 腿关节使用 `v_max = 20 rad/s`，允许增量为 `0.14 rad`；轮关节当前使用 `v_max = 100 rad/s`，允许增量为 `0.30 rad`。两者都使用 `margin = 0.1 rad`：

```text
leg_allowed_delta = 20 rad/s × 0.002 s + 0.1 rad
                  = 0.14 rad
wheel_allowed_delta = 100 rad/s × 0.002 s + 0.1 rad
                     = 0.30 rad
```

- 若轮子本帧 `abs(delta) = 0.20 rad`，小于 `0.30 rad`，连续性检查通过；
- 若轮子本帧 `abs(delta) = 0.60 rad`，大于 `0.30 rad`，认为变化过快，拒绝该帧。

判断条件是 `abs(delta) > allowed_delta`。超限时，本帧返回 `position_discontinuity` 并拒绝：

- 不覆盖上一帧 `MotorState`；
- 不更新 `raw_last`；
- 不更新 `continuous_position`；
- 不刷新上一帧状态时间戳。

保留旧基准很重要：异常帧不能污染后续 unwrap 的参考点。下一帧仍相对于最后一帧已接受数据计算。若轮反馈间隔超过连续性阈值，则先报告位置故障，避免接受可能跨越半个协议周期的返回帧。

若通过检查，再将 `candidate` 写入 `MotorState.position_rad`，更新时间戳及有效状态，然后提交新的 `raw_last` 和 `continuous_position`。关闭 `feedback_continuity_enabled` 只会跳过速度/增量门控，不会关闭已启用的 unwrap。

## 复位语义

`MotorSession::resetRuntimeState()` 清空反馈状态和 unwrap 状态。复位后的第一帧重新建立基准，其连续位置从当前解码值开始；不尝试延续复位前的整圈累计量。若上层要求复位或重新连接后多圈位置绝对连续，需要额外设计持久化或外部基准同步，并评估错误恢复和掉电语义。

## 如何把连续值交给上层

`MotorSession` 接受反馈后，连续角已经放在 `MotorState.position_rad`。`MotorBus::getState()` / `stateSnapshot()` 返回该状态；`RaitdogCanRuntime::collectStates()` 将它复制到对应关节状态的 `position` 字段。之后上层应直接消费这个连续位置，不要再做一次 modulo 或 unwrap。

## 实现类似功能时的步骤

1. **先确认硬件协议语义**：字段位宽、周期、缩放、偏置、正方向、最大反馈频率，以及一帧内字段是否跨字节。
2. **分离单帧解析和跨帧恢复**：协议层解码原始角度到统一单位；会话/驱动层按电机保存 unwrap 状态。
3. **明确启用对象和周期**：只对已确认会周期回绕的关节启用。当前腿、轮反馈都在 ±π 回绕，因此分别配置 2π 周期；硬件或固件改变回绕范围后必须同步更新对应周期。
4. **选取最近周期差并累计**：比较相邻已接受样本，修正超过半周期的差值，再累加。
5. **先检查、后提交状态**：用修正后的差值做速度/跳变门控；拒绝时不要更新状态或 unwrap 基准。
6. **定义初始化和复位行为**：首帧如何定零、重连/清状态后是否丢失历史圈数，都要写清楚。
7. **验证正反向边界和异常**：至少覆盖正向跨界、反向跨界、跨界后继续小步进、异常大跳变被拒且基准不变、复位后重新初始化。
8. **按实际硬件链路检查作用范围**：确认数据确实经过该 unwrap 组件；其他 DDS、UDP 或厂商 SDK 路径需要各自验证，不能因共用 ROS 接口就假设逻辑共用。

## 当前实现对应位置

- 原始角度位域和物理量换算：`src/protocol/jmcu_protocol.cpp`（`unpackRaw()`、`decodeFeedback()`）。
- unwrap 参数和状态：`include/motor_control/motor_types.hpp`、`include/motor_control/motor_session.hpp`。
- unwrap、连续性门控和状态提交：`src/core/motor_session.cpp`（`ingestDetailed()`）。
- 轮电机 unwrap 与速度门限配置、所有关节连续性保护和连续状态上送：`src/libraries/raitdog_can_runtime/src/RaitdogCanRuntime.cpp`（电机注册、`collectStates()`）。
- 跨界、拒帧、持续异常和长反馈空档回放：`src/libraries/raitdog_can_runtime/test/test_position_feedback_replay.cpp`。

## 验证案例

现有 `test_motor_session.cpp` 覆盖以下行为：

- 正向跨界：原始角度 `16382 → 0`，连续角小幅增加而非下降约一个周期；
- 跨界后继续从 `0 → 1` 小步前进；
- 反向跨界：`1 → 16383`，连续角小幅减小；
- 真正超出速度/增量门限的反馈被拒绝，上一帧状态不变；
- 正反向越过多个周期时，轮位置仍持续累积且不受绝对角度范围限制；
- 单帧轮位置尖峰被拒且不污染 unwrap 基准，持续异常达到期限后锁存；
- 轮反馈空档达到期限后在返回帧解包前故障；
- `resetRuntimeState()` 后第一帧重新定基准，不继承旧累计圈数。

每当修改量程、周期、采样率、连续性门限或电机索引映射，都应重跑这些测试，并增加与新硬件边界条件对应的用例。
