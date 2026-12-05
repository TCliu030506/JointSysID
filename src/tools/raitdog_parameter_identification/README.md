# RaitDog 参数辨识

> 定位：这是标定和辨识工具，不是日常部署或行走控制入口。它可能直接占用 CAN 或控制关节，使用前必须停止正式控制链路、准备独立急停并完成单关节机械安全检查。单模组使用入口见 [JointSysID 中文说明](../../../README.md)。

> 若要在 Tronlong RK3588 上直接通过 SocketCAN 做单电机辨识，请使用[Tronlong 板端单电机参数辨识操作手册](docs/raitdog_tronlong_single_motor_identification_zh.md)。该流程使用 standalone CMake 入口，不要求板端安装 ROS 2。

本软件包包含两个相互独立的部分：

- `single_module_identification`：通过 SocketCAN/MotorBus 直接采集单个关节模组的数据；
- `identify_from_file`：无需连接硬件，根据已有数据辨识输出轴的库仑摩擦、粘性阻尼和等效转动惯量。

## 先选对路径

| 目标 | 入口 | 是否接触真机 | 输出 |
|---|---|---|---|
| 单关节采集 | `single_module_identification` | 是，直接 SocketCAN | raw_measurements.csv、metadata.json |
| 离线拟合 | `identify_from_file.py` | 否 | result.yaml、result.json、图表 |
| 补偿对照 | `single_module_compensation_test` | 是，直接 SocketCAN | compensation CSV、轨迹图和统计 |
| 整机辨识 | `RaitdogIdentificationController` | 是，ros2_control | 16 轴采样 CSV |

## 包内结构与原理

`raitdog_identification_core/types.py` 定义数据模型；`io.py` 读写 CSV/YAML/JSON；`signal.py` 处理采样信号；`estimator.py` 拟合库仑摩擦、粘性阻尼和等效惯量；`plotting.py` 输出诊断图。C++ 的 single_module 文件负责直接 CAN 采集/补偿，`RaitdogIdentificationController` 是整机 ros2_control 控制器。YAML 位于 config，规定激励、限幅、CAN ID 和输出位置。

离线辨识不接触硬件，适合先检查数据质量。其余三条路径会占用 CAN 或关节命令接口：必须停止网关/正常 locomotion 控制器，确认急停、机械活动范围和单关节对象。进程锁只能避免本工具的重复运行，不能阻止其他 SocketCAN 客户端发帧。

当前在线采集程序主要用于第一阶段的单模组辨识。同时，本软件包也包含用于安装整机后的
`ros2_control` 参数辨识控制器。

## 数据目录

实验数据建议统一保存在本软件包的 `data` 目录下，并将原始数据与辨识结果分开：

```text
data/
├── single_module/
│   ├── raw/       # 单关节模组原始采集数据
│   └── result/    # 单关节模组离线辨识结果
└── raitdog/
    ├── raw/       # 整机原始采集数据
    └── result/    # 整机离线辨识结果
```

每次实验应使用独立的 `run_name` 子目录，例如
`data/single_module/raw/motor_01_test_19`。采集程序和离线辨识程序都不会自动覆盖已有目录。

## 单关节模组 MotorBus 数据采集

启用 Linux SocketCAN 后端编译软件包：

```bash
# 在 JointSysID 仓库根目录执行
source /opt/ros/humble/setup.bash
colcon build --packages-select motor_control raitdog_parameter_identification \
  --cmake-args -DMOTOR_CONTROL_ENABLE_SOCKETCAN=ON -DMOTOR_CONTROL_BUILD_TESTS=OFF
source install/setup.bash
```

运行前需要配置 CAN 接口（当前 SocketCAN 传输层要求波特率为 1 Mbps），停止所有使用该总线的
`ros2_control` 程序，并准备独立的急停或断电措施：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ros2 run raitdog_parameter_identification single_module_identification \
  --interface can0 --node 2 --command-id 0x002 --feedback-id 0x006 \
  --output src/tools/raitdog_parameter_identification/data/single_module/raw/motor_02_run_01 \
  --amplitudes 2.00,1.50,1.00,0.70,0.45,0.25 \
  --frequencies 0.10,0.20,0.35,0.55,0.85,1.20 --duration 10
```

单模组原始数据统一保存到：

```text
data/single_module/raw/<run_name>/
```

程序会在使能电机前等待新鲜且无故障的反馈。初始保持阶段使用位置/速度增益，之后默认使用
`kp=kd=0` 的正弦转矩激励。程序会持续检查反馈新鲜度、CAN 总线状态、电机故障、温度、位置、
速度和转矩限制。按下 Ctrl+C 或收到 SIGTERM 时会请求安全停止。

程序会为每个 CAN 接口创建进程锁，避免多个采集程序同时占用同一接口。但进程锁无法阻止其他
SocketCAN 客户端发送 CAN 帧，因此运行时必须确保该 CAN 总线仅由本程序控制。

使用 `--dry-run` 可以在不打开 CAN 接口的情况下检查参数：

```bash
ros2 run raitdog_parameter_identification single_module_identification \
  --dry-run --node 2 --command-id 0x002 --feedback-id 0x006
```

也可以把单电机辨识参数写入 YAML 文件。示例配置位于：

```text
config/motor_02_identification.yaml
```

使用 YAML 配置进行检查：

```bash
ros2 run raitdog_parameter_identification single_module_identification \
  --config src/tools/raitdog_parameter_identification/config/motor_02_identification.yaml \
  --dry-run
```

实际辨识时去掉 `--dry-run`。如果需要临时修改某个参数，可以在 `--config` 后继续添加命令行参数，
命令行参数会覆盖 YAML 中的同名配置；例如：

```bash
ros2 run raitdog_parameter_identification single_module_identification \
  --config src/tools/raitdog_parameter_identification/config/motor_02_identification.yaml \
  --duration 40 --amplitudes 6.0,4.5,3.0,2.1,1.35,0.75 \
  --output src/tools/raitdog_parameter_identification/data/single_module/raw/motor_02_identification_02
```

单电机辨识的 YAML 使用 `excitation_frequencies_hz` 和
`excitation_amplitudes_nm` 两个等长数组；第 `i` 个频率和幅值组成一个激励分量。进入激励阶段后的
命令转矩为：

```text
tau_cmd(t) = sum_i A_i * sin(2*pi*f_i*t)
```

其中 `A_i` 来自 `excitation_amplitudes_nm`，`f_i` 来自
`excitation_frequencies_hz`。低频分量主要帮助辨识库仑摩擦 `F`，中频分量主要帮助辨识粘性阻尼
`B`，高频分量主要帮助辨识等效惯量 `I`。所有频率必须严格小于采样率的一半（Nyquist 频率）；例如
`sample_rate_hz: 500` 时，任何分量都必须小于 `250 Hz`。

运行结束后，先检查原始 CSV：正、负速度段的符号是否与电机方向一致；由速度差分得到的加速度符号和
相位是否合理；位置是否在激励后持续漂移；以及命令和反馈转矩是否接近或触发 `max_torque_nm` 饱和。
这些检查异常时，应先处理方向、零位、采样或安全限制问题，再使用数据拟合 `F`、`B`、`I`。

每次运行会生成：

- `raw_measurements.csv`：固定频率采样数据。其中 `torque_nm` 是反馈转矩，
  `command_torque_nm` 是发送的激励转矩，`phase` 用于区分初始保持阶段和激励阶段。
  CSV 中还保留了反馈时间戳和反馈延迟，用于故障诊断；
- `metadata.json`：保存 CAN ID、激励参数、安全限制、初始角度以及运行完成或中止的原因。

## 单模组摩擦补偿效果测试

详细说明见：[单模组前馈补偿测试程序说明](docs/single_module_compensation_test.md)。

`single_module_compensation_test` 使用已经辨识出的 `(f,b,I)` 进行前馈补偿，并通过 MotorBus
控制单个关节模组跟踪正弦位置轨迹。控制律为：

```text
qd   = q0 + A * sin(2*pi*f_excitation*t)
dqd  = A * omega * cos(2*pi*f_excitation*t)
ddqd = -A * omega^2 * sin(2*pi*f_excitation*t)

tau_ff = f * sign(dqd) + b * dqd + I * ddqd
tau_cmd = tau_ff + Kp * (qd - q) + Kd * (dqd - dq)
```

程序下发 `qd`、`dqd`、`Kp`、`Kd` 和 `tau_ff`，默认 `Kp=10`、`Kd=0.2`。
前馈参数通过命令行传入，便于快速替换不同辨识结果：

也可以将所有参数写入 YAML 文件。示例配置位于：

```text
config/motor_01_compensation_test.yaml
```

此时只需要：

```bash
ros2 run raitdog_parameter_identification single_module_compensation_test \
  --config src/tools/raitdog_parameter_identification/config/motor_01_compensation_test.yaml
```

命令行参数会覆盖 YAML 中的同名配置，例如：

```bash
ros2 run raitdog_parameter_identification single_module_compensation_test \
  --config src/tools/raitdog_parameter_identification/config/motor_01_compensation_test.yaml \
  --kp 12 --output /path/to/another_run
```

```bash
ros2 run raitdog_parameter_identification single_module_compensation_test \
  --interface can0 \
  --node 1 \
  --command-id 0x001 \
  --feedback-id 0x005 \
  --friction 3.17 \
  --damping 2.34 \
  --inertia 0.122 \
  --settle-time 2 \
  --duration 20 \
  --amplitude 0.2 \
  --frequency 0.1 \
  --kp 10 \
  --kd 0.2 \
  --max-position-delta 0.5 \
  --max-torque 20 \
  --output src/tools/raitdog_parameter_identification/data/single_module/raw/motor_01_compensation_on_01
```

关闭前馈补偿、保持其他参数完全一致，用于对照实验：

```bash
ros2 run raitdog_parameter_identification single_module_compensation_test \
  --interface can0 --node 1 --command-id 0x001 --feedback-id 0x005 \
  --friction 3.17 --damping 2.34 --inertia 0.122 \
  --settle-time 2 --duration 20 --amplitude 0.2 --frequency 0.1 \
  --kp 10 --kd 0.2 --max-position-delta 0.5 --max-torque 20 \
  --no-compensation \
  --output src/tools/raitdog_parameter_identification/data/single_module/raw/motor_01_compensation_off_01
```

每次测试会生成：

- `compensation_measurements.csv`：目标位置/速度/加速度、前馈转矩、估计总转矩、反馈位置/速度/转矩和误差；
- `metadata.json`：测试参数、补偿参数、运行状态和停止原因；
- `tracking_position.png`：测试结束后自动生成的目标位置与实际反馈位置对比图；
- `tracking_velocity.png`：测试结束后自动生成的目标速度与实际反馈速度对比图。

测试结束时，终端会输出运动阶段的跟踪误差 RMS、平均绝对误差和最大绝对误差（位置与速度）。
默认生成曲线图；如果不需要绘图，可在命令行增加 `--no-plot`，或在 YAML 中设置
`plot_enabled: false`。

位置反馈连续性检查默认开启。临时关闭时增加：

```bash
--no-feedback-continuity
```

也可以在补偿测试 YAML 中设置：

```yaml
feedback_continuity_enabled: true
```

命令行参数优先级高于 YAML，例如 `--no-feedback-continuity` 会覆盖 YAML 中的 `true`。
关闭该检查只建议用于定位电机反馈协议问题，正常辨识时应保持开启。

比较 `compensation_on` 和 `compensation_off` 时，应保持轨迹、`Kp`、`Kd`、安全限制和电机初始状态一致，
重点比较位置误差 RMS、速度误差 RMS、最大位置误差以及反馈转矩变化。该程序用于验证补偿效果，
不会生成新的 `result.yaml` 或 `result.json`。

## 整机 ros2_control 数据采集

整机阶段使用 `ros2_control` 控制器插件，因此该控制器必须是唯一声明并占用 16 个关节接口的
控制器。运行前应先停止或停用正常的 locomotion 控制器，再通过现有的 `controller_manager`
加载辨识控制器。

在硬件启动文件中将 `config/raitdog_identification_controller.yaml` 作为
`controller_manager` 参数文件加载，然后切换控制器：

```bash
ros2 control load_controller --set-state active raitdog_identification_controller
```

具体的启动和切换命令取决于硬件配置，以及当前正在运行的 locomotion 控制器名称。
软件包提供的配置采用顺序辨识方式：每次只给一个关节施加正弦转矩，其余 15 个关节保持初始
位置。这样可以避免同时激励全部 16 个关节，并便于独立辨识每个关节的 `(f,b,I)`。

控制器声明每个关节的 `position`、`velocity`、`effort`、`kp` 和 `kd` 命令接口，读取
`position`、`velocity` 和 `effort` 状态接口。

控制器会生成宽格式 CSV，包含以下列：

```text
velocity_rad_s_00 ... velocity_rad_s_15
torque_nm_00 ... torque_nm_15
```

使用提供的映射文件辨识全部关节：

```bash
ros2 run raitdog_parameter_identification identify_from_file \
  --input src/tools/raitdog_parameter_identification/data/raitdog/raw/robot_run_01/raw_measurements.csv \
  --format csv \
  --config src/tools/raitdog_parameter_identification/config/whole_robot_offline_identification.yaml \
  --joint-names FL_hip_roll_joint,FL_thigh_pitch_joint,FL_knee_joint,FL_wheel_joint,\
FR_hip_roll_joint,FR_thigh_pitch_joint,FR_knee_joint,FR_wheel_joint,\
RL_hip_roll_joint,RL_thigh_pitch_joint,RL_knee_joint,RL_wheel_joint,\
RR_hip_roll_joint,RR_thigh_pitch_joint,RR_knee_joint,RR_wheel_joint \
  --output-dir src/tools/raitdog_parameter_identification/data/raitdog/result/robot_run_01 --no-plots
```

整机原始数据和辨识结果分别保存到：

```text
data/raitdog/raw/<run_name>/
data/raitdog/result/<run_name>/
```

控制器会执行位置、速度、转矩和反馈状态安全检查。如果状态变为非有限值或超过配置限制，
控制器会返回错误并强制发送保持命令。

标准 `ros2_control` 状态接口目前不提供电机温度，因此该控制器无法记录温度。需要温度监控时，
应使用直接 MotorBus 采集阶段。

CSV 所需列已经与默认离线映射匹配。离线估计器会过滤满足
`abs(velocity_rad_s) < velocity_deadband` 的样本。正常辨识时，应检查保存的 `phase` 列，
如果保持阶段包含明显运动，应考虑将其排除。

## 离线辨识命令

CLI 入口为 `identify_from_file`。它可以读取已有的 NPZ 文件，也可以读取 CSV 文件；读取 CSV
时需要在 YAML 配置中显式指定列映射：

离线辨识也支持完整 YAML 配置。电机 2 的示例配置位于：

```text
config/motor_02_offline_identification.yaml
```

该文件包含输入数据、输出目录、关节名称、辨识参数、CSV 列映射以及绘图/覆盖选项。使用完整
配置时只需要传入 `--config`：

```bash
ros2 run raitdog_parameter_identification identify_from_file \
  --config src/tools/raitdog_parameter_identification/config/motor_02_offline_identification.yaml
```

如果输出目录已经存在，需要在 YAML 中设置 `overwrite: true`，或在命令行增加 `--overwrite`。
命令行参数优先级高于 YAML，例如：

```bash
ros2 run raitdog_parameter_identification identify_from_file \
  --config src/tools/raitdog_parameter_identification/config/motor_02_offline_identification.yaml \
  --output-dir /path/to/another_result \
  --no-plots
```

除非指定 `--overwrite`，否则输出目录不能已经存在。

程序会生成 `result.yaml` 和 `result.json`。除非指定 `--no-plots`，否则还会为每个关节生成 PNG
诊断图。

返回值为 2 表示所有关节的辨识结果均无效；输入文件、配置文件或输出目录错误时返回 1。

## 输入数据格式

NPZ 输入支持以下通用键名。每个数组包含 `N` 个采样点和 `J` 个输出关节；一维速度和转矩数组
会被规范化为单关节数据。

| 字段 | 通用键名 | 形状和单位 |
| --- | --- | --- |
| 时间 | `time`、`timestamp`、`timestamp_s` | `(N)`，秒 |
| 速度 | `dq`、`velocity`、`velocity_rad_s` | `(N, J)`，rad/s |
| 转矩 | `tau`、`torque`、`torque_nm` | `(N, J)`，Nm |
| 位置 | `q`、`position`、`position_rad` | 可选，`(N, J)`，rad |
| 加速度 | `ddq`、`acceleration`、`acceleration_rad_s2` | 可选，`(N, J)`，rad/s² |

软件包也支持带有匹配后缀的预处理 NPZ 文件，例如 `dq_joint_train`、`ddv_joint_train` 和
`friction_target_train`（或 `tau_joint_train`）。这类文件可以使用正标量 `dt` 代替时间数组。
可选的 `joint_names` 用于提供输出轴名称。

使用 `--split train`（默认值）、`--split val` 或 `--split all` 可以显式选择预处理数据划分。
`all` 会按照训练集、验证集的顺序拼接可用数据；通用 NPZ 文件不包含验证集划分。

CSV 输入采用显式列映射：配置文件必须包含 `csv_column_map`，将 `timestamp_s` 映射到一列，
并将 `velocity_rad_s`/`torque_nm` 映射到一列或长度相同的多列。当前不会从 CSV 读取加速度，
因此加速度会根据速度估计得到。

## 模型和信号处理

每个输出关节独立使用以下模型进行辨识：

```text
tau = f * sign(dq) + b * dq + I * ddq
```

其中：

- `f`：库仑摩擦，单位 Nm；
- `b`：粘性阻尼，单位 Nm/(rad/s)；
- `I`：等效转动惯量，单位 kg·m²。

辨识采用带非负约束和正则化的最小二乘法。正转矩、正速度和正加速度均遵循输出轴关节坐标系
的正方向约定。

如果输入文件中的时间戳、速度、加速度或转矩包含非有限值，数据加载阶段会拒绝该文件。
对于每个关节，还会删除满足 `abs(dq) < velocity_deadband` 的样本；默认死区为 `0.05 rad/s`。

如果输入数据包含加速度，则直接使用输入值；否则 CLI 会使用 Savitzky–Golay 一阶导数，
根据配置的奇数窗口、拟合阶数和均匀采样间隔估计加速度。

默认配置位于：

```text
config/offline_identification.yaml
```

`select_valid_samples` 专门用于单关节数据。对于矩阵输入，应使用 `valid_sample_masks`，
它会返回独立的 `(N, J)` 掩码，避免一个关节的速度死区样本丢弃其他关节的数据。

`fit_robot` 严格对应 16 关节机器狗接口。`fit_joint_collection` 是面向任意非空、有名称关节集合
的通用公开 API，也支持 CLI 使用的 Project 2 预处理 12 关节测试数据。

## 结果和警告

两种结果格式均包含模型名称、输出轴单位声明、滤波配置、后端元数据以及每个关节的结果。
参数名称为：

- `coulomb_friction_nm`：库仑摩擦；
- `viscous_damping_nms_rad`：粘性阻尼；
- `equivalent_inertia_kgm2`：等效转动惯量。

评价指标包括训练集和验证集的 RMSE（单位 Nm）、相对 RMSE、条件数、样本数以及 `valid` 标志。

无效结果仍会保留对应的关节条目，并通过 `valid: false` 和可读的 `warnings` 说明原因。
求解前被判定为无效的结果，其参数会保留为零；如果带约束求解器没有收敛，则保留求解器返回的
参数值。

典型警告包括：有效样本过少、训练集划分后样本过少、非负求解器边界、无约束参数明显为负、
求解器不收敛，以及转矩 RMS 为零导致相对 RMSE 未定义。

秩亏回归矩阵会使该关节结果无效；条件数达到或超过 `1e12` 的满秩回归矩阵会保留结果，但会
提示严重病态。某个关节无效不会阻止其他关节继续辨识；至少有一个关节有效时，整个进程仍视为
成功。

## 当前范围

整机 `ros2_control` 数据采集、动力学补偿和自动微分优化目前不属于第一版在线 MotorBus 后端，
这些内容属于后续实现计划。
