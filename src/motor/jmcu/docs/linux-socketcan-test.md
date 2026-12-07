# Linux SocketCAN 迁移与测试

上层 `MotorBus`、安全状态机和 JMCU 协议代码保持不变，只把 Kvaser transport 替换为 `makeSocketCanTransport()`。

## 配置接口

程序不修改 Linux 网络接口的波特率。真实 CAN 设备应先由系统配置：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip -details link show can0
```

## 构建

```bash
cmake --preset linux-debug
cmake --build --preset linux-debug
ctest --preset linux-debug --output-on-failure
```

只监视运行：

```bash
./build/linux-debug/monitor_motor can0
```

## vcan 软件测试

```bash
sudo modprobe vcan
sudo ip link add dev vcan0 type vcan
sudo ip link set vcan0 up
candump vcan0
```

另一终端可注入一帧节点 2 的反馈：

```bash
cansend vcan0 006#0000000000000000
```

预期应用能解码 ID `0x006`，同时周期发送安全失能的 ID `0x002`。`vcan` 只验证软件链路，不能替代真实电机的接线、终端电阻和急停测试。

当前 Windows 开发机没有 Linux/WSL 工具链，因此 SocketCAN 源码需要在 Linux 主机或目标开发板上执行上述构建验证。
