# Kvaser Leaf Light v2 + JMCU 电机 CAN 调试记录

本文记录已在本工作区实机验证的 Linux 调试流程。当前设备为 Kvaser Leaf Light v2，四台电机使用一条 CAN 总线，波特率为 1 Mbps。

## 已确认的通信映射

| 电机节点 | 控制 ID | 反馈 ID |
|---:|---:|---:|
| 1 | `0x001` | `0x005` |
| 2 | `0x002` | `0x006` |
| 3 | `0x003` | `0x007` |
| 4 | `0x004` | `0x008` |

失能测试帧为：

```text
1F FF 80 00 00 00 08 00
```

例如电机1：

```bash
cansend can0 001#1fff800000000800
```

该帧只用于失能状态通信测试，不是使能或运动指令。

## 本次问题的根因链

1. Windows BUSMASTER 在同一套电机、供电、线缆和协议下能收到 `0x005`–`0x008`，因此电机 ID、供电和协议格式不是首要问题。
2. Ubuntu 自带的 `kvaser_usb` 能创建 `can0`，但发送一段时间后出现：

   ```text
   No buffer space available
   cannot find free context
   __can_get_echo_skb ... out of bounds
   ```

   这表示 Kvaser USB 发送完成上下文没有正常释放，继续发送只会把 qdisc/TX context 填满。
3. 安装 Kvaser 官方 SocketCAN 驱动后，问题仍可能保留在 Kvaser 设备内部的发送队列状态中；拔出 USB、等待数秒再插回，清除了设备状态。
4. Windows 中的 `BTR0=00、BTR1=14、Clock=16、Samples=1` 对应 1 Mbps、75% 采样点。Linux 默认生成的 24 MHz/12 TQ 时序虽然也是 1 Mbps/75%，但没有复现 Windows 的 8 TQ 分段。
5. 使用以下 24 MHz、8 TQ 配置后，Linux 收到电机1的真实反馈 `0x005`；随后 `monitor_motor` 成功收到四台电机的反馈。

## 推荐启动流程

### 1. 确认驱动和设备

```bash
uname -r
modinfo kvaser_usb | grep -E 'filename|srcversion'
ip -details link show can0
```

官方 SocketCAN 模块应显示类似：

```text
/lib/modules/5.15.0-1082-realtime/updates/kvaser_usb.ko
```

如果 `can0` 长时间出现 `No buffer space available`、`cannot find free context` 或 `echo_skb out of bounds`，先停止所有 `candump`、`cansend` 和电机程序，拔出 Kvaser USB，等待 5 秒后重新插入。

### 2. 设置与 Windows 相同的时序

不要输入 `downwn`、`upup` 等拼写错误；每条命令单独执行：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can tq 125 prop-seg 4 phase-seg1 1 phase-seg2 2 sjw 1
sudo ip link set can0 up
```

确认结果：

```bash
ip -details link show can0
```

应看到：

```text
bitrate 1000000 sample-point 0.750
tq 125 prop-seg 4 phase-seg1 1 phase-seg2 2 sjw 1
```

当前 Leaf Light v2 驱动不接受本次使用的 `berr-reporting on` 参数；收到 `RTNETLINK answers: Invalid argument` 时不要把它加入配置。最终是否可用，以 `can0` 为 `UP` 且 `ip -details` 显示正确时序为准。

### 3. 先测试一个电机

终端1只监听电机1反馈：

```bash
candump -tz can0,005:7ff
```

终端2发送一帧失能命令：

```bash
cansend can0 001#1fff800000000800
sleep 1
ip -s link show can0
```

正确结果应在终端1看到类似：

```text
can0  005  [8]  00 80 45 FF DF FC 11 A5
```

### 4. 使用 motor_control 测试四台电机

```bash
cd ~/Lab_WS/quadruped_ros2_control_ws
./build/motor_control/monitor_motor can0
```

程序先测试节点1；看到有效且无故障反馈后按回车进入四电机测试。预期反馈 ID 为 `005`、`006`、`007`、`008`，输出中的 `online=1` 表示该节点在当前周期收到有效反馈。

## 故障判断表

| 现象 | 含义 | 优先处理 |
|---|---|---|
| `candump` 只有 `001` | 本机发送回显，不是电机反馈 | 先检查时序和实际总线反馈 |
| `TX bytes=0`，出现 `echo_skb` | Kvaser 驱动/设备发送上下文异常 | 停止程序，拔插 Kvaser USB |
| `No buffer space available` | 发送队列或 TX context 已耗尽 | 不要继续高频发送，先复位设备 |
| TX 正常、RX 为 0，Windows 同总线正常 | Linux 位时序或设备状态不匹配 | 采用 125 ns/8 TQ 配置并拔插 USB |
| 收到 `005` 但没有 `006`–`008` | 部分节点未响应 | 单独监听对应反馈 ID，检查该节点供电/状态 |
| `online=1` 与 `online=0` 间偶尔变化 | 反馈周期或总线负载边界问题 | 降低测试发送频率并检查总线终端匹配 |

## 经验原则

- 先用单帧失能命令验证底层 CAN，再运行周期程序；不要一开始就用 500 Hz 程序压测。
- `can0 UP` 只代表 Linux 接口打开，不代表电机已反馈；必须看到对应反馈 ID。
- 本机回显不等于电机回包；电机1必须看到 `0x005`，四电机必须看到 `0x005`–`0x008`。
- Windows 能通信时，优先对照 Windows 的波特率、采样点、时序分段和设备固件，不要先修改 JMCU ID 或协议代码。
- Kvaser 官方 Linux SocketCAN 驱动与 CANlib 是两条不同路径；当前项目继续使用 SocketCAN，应用层不需要改成 CANlib。

## 反馈位置偶发突变：当前记录与临时处理

参数辨识测试曾观察到位置在一个 2 ms 采样周期内突然变化约 `0.17 rad`，随后下一帧恢复；历史较大幅值测试中还出现过超过 `1 rad` 的同类现象。
异常帧的反馈速度没有对应的大幅变化，且 `ip -s link show can0` 未显示 CAN 总线错误或丢帧。

当前问题的定位结论是：突变已经出现在原始 `0x005` CAN 反馈帧中，不是 CSV 保存或绘图脚本产生的。当前不能仅凭软件证据断定异常一定由电机内部产生，仍需排除重复 CAN ID 和实际协议字段布局不一致。

建议联系电机工程师时提供以下信息：

1. 电机节点、控制 ID、反馈 ID、波特率和采样点；
2. 异常前后至少各一帧的完整 8 字节 CAN 数据；
3. 异常帧对应的电机位置、速度、力矩和工作状态；
4. 是否只有一个电机连接在 CAN 总线上时仍会复现；
5. 电机固件版本、编码器类型、零位校准状态和供电/线缆情况。

当前软件的临时保护位于 `MotorSession::ingestDetailed()`：

- 位置变化超过 `max_feedback_velocity_rad_s * dt + feedback_position_margin_rad` 时拒绝该帧；
- 使用上一帧有效的完整反馈状态；
- 不刷新上一帧有效状态的 `received_at`；
- 统计拒绝帧数量；
- 如果连续异常超过反馈超时时间，则沿用现有安全失能路径。

该处理只用于隔离偶发异常帧，不能替代电机侧故障修复。测试结束后应检查终端输出和 `metadata.json` 中的
`discontinuous_feedback_frames`；该值非零时，应保留原始 CAN 日志并谨慎使用辨识结果。
