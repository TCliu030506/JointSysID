# 单模组前馈补偿测试程序说明

程序名称：

```text
single_module_compensation_test
```

该程序通过 `MotorBus + SocketCAN` 控制一个关节模组，用已经辨识出的 `f、b、I` 计算前馈转矩，验证补偿是否能够改善位置跟踪效果。

## 1. 控制逻辑

程序生成正弦位置轨迹：

```text
qd   = q0 + A * sin(omega * t)
dqd  = A * omega * cos(omega * t)
ddqd = -A * omega^2 * sin(omega * t)
```

`q0` 是测试开始时的位置，`A` 是轨迹幅值，`omega=2*pi*frequency`。
`qd、dqd、ddqd` 是程序生成的目标轨迹，不是电机反馈值；反馈值是 `q` 和 `dq`。

前馈补偿模型：

```text
tau_ff = f * sign(dqd) + b * dqd + I * ddqd
```

位置反馈项：

```text
tau_pd = Kp * (qd - q) + Kd * (dqd - dq)
```

程序向电机发送：

```text
position_rad   = qd
velocity_rad_s = dqd
kp             = Kp
kd             = Kd
torque_nm      = tau_ff
```

默认增益为 `Kp=10、Kd=0.2`。

## 2. 补偿方向

当前程序使用目标速度 `dqd` 判断摩擦方向：

```text
dqd > 0  -> 库仑摩擦补偿为正
dqd < 0  -> 库仑摩擦补偿为负
dqd = 0  -> 库仑摩擦项为 0
```

这是抵消摩擦的正确方向：摩擦阻碍运动，电机需要施加与运动方向相同的转矩。

| 参数 | 含义 | 单位 |
| --- | --- | --- |
| `f` | 库仑摩擦 | Nm |
| `b` | 粘性阻尼 | Nms/rad |
| `I` | 等效转动惯量 | kg·m² |

## 3. YAML 配置

配置文件：

```text
config/motor_01_compensation_test.yaml
```

直接使用配置文件运行：

```bash
ros2 run raitdog_parameter_identification single_module_compensation_test \
  --config src/tools/raitdog_parameter_identification/config/motor_01_compensation_test.yaml
```

配置中的关键参数：

```yaml
interface: can0
node: 1
command_id: 0x001
feedback_id: 0x005
position_amplitude_rad: 0.1
excitation_frequency_hz: 0.1
settle_time_s: 2.0
duration_s: 10.0
kp: 10.0
kd: 0.2
coulomb_friction_nm: 3.17
viscous_damping_nms_rad: 2.34
equivalent_inertia_kgm2: 0.122
compensation_enabled: true
plot_enabled: true
feedback_continuity_enabled: true
max_position_delta_rad: 0.3
max_torque_nm: 10.0
```

`f、b、I` 是当前候选参数，后续只修改这三个值即可。

反馈位置连续性检查默认开启。如果需要临时观察未经保护的原始反馈行为，可以增加：

```bash
--no-feedback-continuity
```

关闭后，位置突变帧会直接进入测试程序和 CSV；实机测试通常不建议关闭。

配置优先级为：

```text
默认值 < YAML 文件 < 命令行参数
```

例如临时覆盖 `Kp`：

```bash
ros2 run raitdog_parameter_identification single_module_compensation_test \
  --config src/tools/raitdog_parameter_identification/config/motor_01_compensation_test.yaml \
  --kp 12 --output /path/to/another_run
```

## 4. 编译和运行

```bash
# 在 JointSysID 仓库根目录执行
source /opt/ros/humble/setup.bash
colcon build --packages-select motor_control raitdog_parameter_identification \
  --cmake-args -DMOTOR_CONTROL_ENABLE_SOCKETCAN=ON -DMOTOR_CONTROL_BUILD_TESTS=OFF
source install/setup.bash
```

运行前确认 CAN 总线为 1 Mbps、没有其他控制程序占用总线、输出轴没有机械限位，并准备急停或断电措施。

第一次建议使用 `0.05~0.1 rad` 幅值、`0.1 Hz` 频率、`10 s` 时间和 `0.3 rad` 位置安全范围。
不要一开始使用辨识时的 `6~10 Nm` 大转矩；本程序是位置跟踪测试，PD 项和前馈项会共同产生输出转矩。

## 5. ON/OFF 对照测试

补偿开启测试直接使用 YAML 中的 `compensation_enabled: true` 和输出路径。

关闭补偿时保持其他参数不变：

```bash
ros2 run raitdog_parameter_identification single_module_compensation_test \
  --config src/tools/raitdog_parameter_identification/config/motor_01_compensation_test.yaml \
  --no-compensation \
  --output src/tools/raitdog_parameter_identification/data/single_module/raw/motor_01_compensation_off_01
```

推荐目录：

```text
data/single_module/raw/motor_01_compensation_on_01/
data/single_module/raw/motor_01_compensation_off_01/
```

补偿开启时使用 YAML 中的输出目录；关闭补偿时必须指定新的 `--output`，避免覆盖已有目录。

## 6. 输出文件

每次测试生成：

```text
compensation_measurements.csv
metadata.json
tracking_position.png
tracking_velocity.png
```

其中 `tracking_position.png` 和 `tracking_velocity.png` 分别是测试结束后自动生成的目标位置/速度
与实际反馈位置/速度对比图，默认只绘制 `trajectory` 阶段。若暂时不需要绘图，可以在命令行增加 `--no-plot`，或将 YAML 中的
`plot_enabled` 设置为 `false`。

测试结束时，终端还会输出以下跟踪误差指标：

```text
position error RMS       # 位置误差均方根
position error mean abs  # 位置误差绝对值平均值
position error max abs   # 最大绝对位置误差
velocity error RMS       # 速度误差均方根
velocity error max abs   # 最大绝对速度误差
```

这些指标只统计运动的 `trajectory` 阶段，不包含开始时的保持阶段。位置误差定义为
`qd - q`，速度误差定义为 `dqd - dq`。

CSV 主要列：

| 列名 | 含义 |
| --- | --- |
| `position_rad` | 反馈位置 `q` |
| `velocity_rad_s` | 反馈速度 `dq` |
| `target_position_rad` | 目标位置 `qd` |
| `target_velocity_rad_s` | 目标速度 `dqd` |
| `target_acceleration_rad_s2` | 目标加速度 `ddqd` |
| `feedforward_torque_nm` | 模型计算的 `tau_ff` |
| `estimated_total_torque_nm` | 前馈加 PD 误差项的估计转矩 |
| `torque_nm` | 电机反馈转矩 |
| `position_error_rad` | `qd-q` |
| `velocity_error_rad_s` | `dqd-dq` |
| `phase` | `hold` 或 `trajectory` |

## 7. 如何判断补偿有效

比较 ON 和 OFF 两次测试的：

1. `position_error_rad` 的 RMS；
2. `velocity_error_rad_s` 的 RMS；
3. 最大位置误差；
4. `torque_nm` 的 RMS 和峰值；
5. 是否触发安全保护。

理想情况下，开启补偿后位置误差和速度误差减小，反馈转矩更平滑，且不触发保护。

如果开启补偿后误差变大，优先检查：

1. `f、b、I` 是否来自同一个输出轴；
2. 位置和转矩正方向是否一致；
3. 是否撞到机械限位；
4. `estimated_total_torque_nm` 是否过大；
5. 轨迹幅值和频率是否过高。

查看数据：

```bash
wc -l data/single_module/raw/motor_01_compensation_on_01/compensation_measurements.csv
cat data/single_module/raw/motor_01_compensation_on_01/metadata.json
```

当前版本只用于单个关节模组验证，不自动从 `result.yaml` 读取参数，也不自动生成 ON/OFF 统计结果。
