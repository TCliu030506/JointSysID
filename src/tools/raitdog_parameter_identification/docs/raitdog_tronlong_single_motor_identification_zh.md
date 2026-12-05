# Tronlong 板端单电机参数辨识操作手册

本文用于在 Tronlong RK3588 板上直接连接 JMCU 电机，采集单电机的速度、转矩和位置数据，并在开发机上离线辨识库仑摩擦、粘性阻尼和等效转动惯量。

## 1. 适用架构

本流程使用 `raitdog_parameter_identification` 中已有的 `single_module_identification` 采集逻辑，但通过 standalone CMake 入口编译，因此板端不需要 ROS 2：

```text
Tronlong RK3588
  single_module_identification
        │  Linux SocketCAN
        ▼
      单个 JMCU 电机

开发机
  identify_from_file
        │
        ▼
  result.yaml / result.json / 诊断图
```

这是一种“直接 CAN 模式”。测试期间不能运行 `raitdog_rt_gateway`，也不能运行其他会访问同一 CAN 接口的程序。网关模式和直接 CAN 模式必须二选一。

## 2. 代码和文件

| 文件 | 用途 |
|---|---|
| `src/tools/raitdog_parameter_identification/src/single_module_identification.cpp` | 单电机反馈等待、正弦转矩激励、采样、限幅和安全停止 |
| `src/tools/raitdog_parameter_identification/standalone/CMakeLists.txt` | 脱离 ROS 2 的板端交叉编译入口 |
| `src/tools/raitdog_parameter_identification/config/tronlong_can2_motor_04_identification.yaml` | CAN2、节点 4 的保守首轮配置 |
| `src/deploy/raitdog_rt_gateway/scripts/build_parameter_identification_for_tronlong.sh` | 使用 Tronlong SDK 编译板端程序 |
| `src/deploy/raitdog_rt_gateway/scripts/deploy_single_module_identification_to_tronlong.sh` | 上传程序和配置，不会自动启动测试 |
| `src/tools/raitdog_parameter_identification/scripts/identify_from_file.py` | 读取 CSV 并离线拟合参数 |

## 3. 安全前提

开始前必须满足：

1. 电机或关节有可靠机械支撑，运动范围内没有人员和障碍物；
2. 操作员可以立即使用硬件急停或切断电机电源；
3. 首轮只连接一个电机，或确认其他电机不会响应当前 CAN 总线上的命令；
4. 已确认 CAN-H、CAN-L、终端电阻、供电和电机节点 ID；
5. 测试时没有网关、控制器、调试脚本或其他 SocketCAN 客户端同时发送命令；
6. 首轮使用保守的转矩、位置和速度上限。

软件保护不能替代硬件急停。出现异常振动、撞限位、反馈中断、CAN `ERROR-PASSIVE`/`BUS-OFF`、温度快速升高或无法确认电机状态时，立即切断电机电源。

## 4. 当前 CAN 映射

原部署工程采用以下 JMCU ID 作为示例。实际测试以待测设备的协议和接线为准。

| 总线 | 节点 | 命令 ID | 反馈 ID |
|---|---:|---:|---:|
| CAN2 | 1 | `0x001` | `0x005` |
| CAN2 | 2 | `0x002` | `0x006` |
| CAN2 | 3 | `0x003` | `0x007` |
| CAN2 | 4 | `0x004` | `0x008` |
| CAN3/CAN4/CAN5 | 1～4 | 同上 | 同上 |

`node` 是电机节点号，不能填写 UDP 轴索引。测试其他电机时，必须同时修改 `interface`、`node`、`command_id` 和 `feedback_id`。

## 5. 在 Ubuntu/SDK 主机上编译

不要在 Windows 共享目录中编译。先将工作区复制到 Ubuntu 本地磁盘，并确认 Tronlong SDK 已安装。

```bash
# 在 JointSysID 仓库根目录执行

export SDK_ROOT=$HOME/DR1/SDK_2025.1
export PATH=$SDK_ROOT/device/output/anlogic_dr1m90/buildroot/host/bin:$PATH

which aarch64-linux-gnu-g++
```

`which` 应该指向 SDK 内的交叉编译器。

首次使用时，确保脚本是 Unix 换行并具有执行权限：

```bash
sed -i 's/\r$//' \
  src/deploy/raitdog_rt_gateway/scripts/build_parameter_identification_for_tronlong.sh \
  src/deploy/raitdog_rt_gateway/scripts/deploy_single_module_identification_to_tronlong.sh

chmod +x \
  src/deploy/raitdog_rt_gateway/scripts/build_parameter_identification_for_tronlong.sh \
  src/deploy/raitdog_rt_gateway/scripts/deploy_single_module_identification_to_tronlong.sh
```

执行编译：

```bash
src/deploy/raitdog_rt_gateway/scripts/build_parameter_identification_for_tronlong.sh
```

默认产物为：

```text
build/raitdog_parameter_identification_aarch64/single_module_identification
```

脚本末尾的 `file` 输出必须包含 `ARM aarch64`。如果找不到 `yaml-cpp`，需要在 Tronlong SDK 的 Buildroot 配置中提供对应的目标库和头文件；当前网关本身也依赖 `yaml-cpp`。

## 6. 上传到 Tronlong

使用默认板卡地址：

```bash
src/deploy/raitdog_rt_gateway/scripts/deploy_single_module_identification_to_tronlong.sh \
  root@board-host
```

脚本只创建目录并复制文件，不会配置 CAN、不启动电机，也不会启动网关。默认板端文件为：

```text
/root/raitdog_parameter_identification/single_module_identification
/root/raitdog_parameter_identification/config/tronlong_identification.yaml
/root/raitdog_parameter_identification/setup_can_interfaces.sh
/root/raitdog_parameter_identification/raw/
```

如需使用其他二进制或配置：

```bash
.../deploy_single_module_identification_to_tronlong.sh \
  root@board-host \
  build/raitdog_parameter_identification_aarch64/single_module_identification \
  src/tools/raitdog_parameter_identification/config/tronlong_can2_motor_04_identification.yaml
```

## 7. 板端准备和通信检查

登录板端：

```bash
ssh root@board-host
cd /root/raitdog_parameter_identification
```

停止所有可能占用 CAN 的程序：

```sh
killall raitdog_rt_gateway 2>/dev/null || true
killall single_module_identification 2>/dev/null || true
```

确认 CAN 接口存在：

```sh
ip -br link | grep -E '^can[2-5]+'
```

如果板端尚未出现 CAN 接口，请先根据所用板卡和镜像的说明启用对应 CAN 控制器。

只配置实际使用的接口。例如默认配置使用 CAN2：

```sh
# 该脚本只配置 CAN，不启动网关或电机辨识程序。
./setup_can_interfaces.sh can2
ip -s -details link show can2
```

应确认：

- 管理状态为 `UP`；
- bitrate 为 `1000000`；
- CAN 状态为 `ERROR-ACTIVE`；
- RX/TX 错误计数没有快速增长。

可以另开一个终端观察反馈帧：

```sh
candump -L can2
```

如果没有 `candump`，至少应通过辨识程序启动时的反馈等待结果确认电机在线。不要只根据通用网络状态中的 `NO-CARRIER` 判断 FPGA CAN 失败，应结合 CAN 状态和收发计数判断。

## 8. 先做 dry-run

dry-run 不打开 CAN，也不会使能电机：

```sh
./single_module_identification \
  --config ./config/tronlong_identification.yaml \
  --dry-run
```

重点检查：

- `interface=can2`；
- 节点号和命令/反馈 ID 正确；
- 激励频率和幅值数量相同；
- `max_torque_nm`、`max_velocity_rad_s`、`max_position_delta_rad` 符合首轮测试计划；
- 输出目录位于板端可写路径。

## 9. 执行首轮辨识

确认机械和急停条件后执行：

```sh
./single_module_identification --config ./config/tronlong_identification.yaml
```

默认首轮配置为：

```text
采样率：500 Hz
保持时间：2 s
激励时间：20 s
最大位置变化：0.30 rad
最大速度：4.0 rad/s
最大命令/反馈转矩：3.0 Nm
温度上限：70 ℃
```

正弦多频激励为：

```text
tau_cmd(t) = Σ A_i sin(2π f_i t)
```

程序会先等待新鲜反馈，然后以保持转矩模式启动电机；进入激励阶段后使用 `kp=0`、`kd=0` 和正弦转矩。程序会持续检查反馈新鲜度、CAN 健康度、电机故障、温度、位置、速度和转矩。按 `Ctrl+C` 会执行保持后失能。

也可以临时覆盖参数，例如重新指定输出目录：

```sh
./single_module_identification \
  --config ./config/tronlong_identification.yaml \
  --duration 40 \
  --output ./raw/motor_04_run_02
```

## 10. 采集结果检查

完成后检查：

```sh
ls -l ./raw/motor_04_run_01
head -n 3 ./raw/motor_04_run_01/raw_measurements.csv
cat ./raw/motor_04_run_01/metadata.json
```

必须保留原始 CSV 和 metadata，不要直接覆盖已有实验目录。CSV 主要字段为：

| 字段 | 含义 |
|---|---|
| `position_rad` | 反馈位置 |
| `velocity_rad_s` | 反馈速度 |
| `torque_nm` | 反馈转矩 |
| `command_torque_nm` | 发送的激励转矩 |
| `motor_temperature_c` / `mos_temperature_c` | 温度 |
| `error_code` / `error_rank` | 电机故障信息 |
| `phase` | `hold` 或 `excitation` |

在离线拟合前应检查：正负速度方向是否正确、速度是否连续、位置是否越过预期范围、命令转矩是否饱和，以及反馈转矩是否存在明显丢帧或异常跳变。

## 11. 在开发机上离线辨识

将数据复制回 ROS 2/开发机工作区。例如：

```bash
scp -r root@board-host:/root/raitdog_parameter_identification/raw/motor_04_run_01 \
  src/tools/raitdog_parameter_identification/data/single_module/raw/
```

复制或编辑 `motor_04_offline_identification.yaml`，至少修改其中的 `input` 和 `output_dir` 为本次实验目录，然后运行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 run raitdog_parameter_identification identify_from_file \
  --config src/tools/raitdog_parameter_identification/config/motor_04_offline_identification.yaml
```

输出包括：

```text
result.yaml
result.json
每个关节的诊断图 PNG
```

模型为：

```text
tau = f * sign(dq) + b * dq + I * ddq
```

其中 `f` 为库仑摩擦，`b` 为粘性阻尼，`I` 为等效转动惯量。重点查看 `valid`、RMSE、条件数、有效样本数和 warnings。若条件数很大、有效样本过少、转矩长期饱和或正负速度覆盖不足，应重新设计激励并重复采集。

## 12. 测试结束和恢复网关

确认辨识程序已经退出并且电机已失能：

```sh
pgrep -a single_module_identification || true
```

重新进入网关模式前，重新配置需要使用的 CAN 接口，并按照网关手册启动 `raitdog_rt_gateway`。不要在单电机辨识程序仍运行时启动网关。

## 13. 常见问题

### 程序提示找不到反馈

依次检查：

1. 电机供电和急停状态；
2. CAN-H/CAN-L 和终端电阻；
3. `can2` 是否为 `UP`、1 Mbps、`ERROR-ACTIVE`；
4. `node`、`command_id`、`feedback_id` 是否匹配；
5. 是否仍有网关或其他 CAN 程序占用/发送。

### 程序启动失败并提示 CAN 被占用或通信异常

停止网关、监视器和其他直接 CAN 客户端。进程锁只能防止多个辨识程序重复运行，不能阻止其他程序发送 CAN 帧。

### 交叉编译时提示 ROS 2 或 ament 缺失

不要使用完整 ROS 2 包的 colcon 构建命令；本流程必须使用：

```text
src/tools/raitdog_parameter_identification/standalone/CMakeLists.txt
```

并运行 `build_parameter_identification_for_tronlong.sh`。

### 编译时提示 `fatal error: filesystem: No such file or directory`

Tronlong SDK 当前使用 GCC 7.5，目标 C++ 标准库可能只有实验性的 filesystem 支持，不能提供 C++17 的 `<filesystem>` 头文件。单电机板端采集器已经改用 POSIX `stat/mkdir` 管理输出目录，不需要安装额外的 filesystem 库。同步最新源码后直接重新执行编译脚本即可；不需要修改 CAN 配置，也不需要给链接器额外添加 `-lstdc++fs`。

### 板端提示 `not found`，但文件存在

检查 ELF 架构、动态库和脚本换行：

```sh
file ./single_module_identification
ldd ./single_module_identification 2>/dev/null || true
```

如果是脚本执行失败，通常是 Windows CRLF；如果是二进制执行失败，通常是架构错误或目标 sysroot 中缺少动态库。

### 离线辨识导入时报 `np.floating[Any]` 或 `type object is not subscriptable`

这是开发机 NumPy 版本较旧导致的类型注解兼容问题，不是实验 CSV 错误。最新源码已将该注解改为运行时兼容的 `np.ndarray`，数据类型和有限值检查仍由数据加载逻辑执行。同步源码、重新执行 `colcon build` 并重新 `source install/setup.bash` 后再运行离线辨识。
