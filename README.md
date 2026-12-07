# JointSysID

JointSysID 是单关节模组台架工具，覆盖 JMCU 电机采集、最小二乘辨识、数据分析和摩擦前馈补偿对照。辨识核心以记录文件为输入，可在没有电机和 CAN 驱动的电脑上运行。

`src/experiment/` 提供命令、实验流程和示例配置，`src/identification/` 提供独立的数值拟合，`src/motor/` 实现电机接口和 JMCU 适配，`src/data/` 保存本地实验结果。当前 JMCU 后端支持 Ubuntu SocketCAN 和 Windows Kvaser CANlib，其他电机可实现 [单电机接口](src/motor/motor.hpp)。

## 对拖台关节模组辨识方案图

```mermaid
flowchart TB
    subgraph BENCH["对拖台机械连接与控制"]
        direction LR
        DUT["被测电机模组<br/>MIT 纯力矩<br/>零力矩基准或低频正弦力矩"]
        SENSOR["力矩传感器<br/>测量轴间传递力矩"]
        DRAG["对拖电机<br/>速度闭环<br/>多频正弦速度"]
        DUT ---|"转接件 → 联轴器"| SENSOR
        SENSOR ---|"联轴器 → 转接件"| DRAG
    end
    BENCH --> ACQ["同步采集<br/>被测电机力矩指令、传递力矩、实测速度"]
    ACQ --> FIT["离线最小二乘辨识<br/>由实测速度估算加速度，求惯量 J、黏滞系数 B、库仑摩擦 Fc"]
    FIT --> TEST["补偿验证<br/>同一目标力矩下对比 OFF / ON 的传递力矩误差"]

    classDef motor fill:#dbeafe,stroke:#2563eb,color:#172554
    classDef sensor fill:#fef3c7,stroke:#b45309,color:#451a03
    classDef workflow fill:#dcfce7,stroke:#15803d,color:#14532d
    class DUT,DRAG motor
    class SENSOR sensor
    class ACQ,FIT,TEST workflow
```

**两种激励各有用途：** 对拖速度轨迹提供辨识所需的速度和加速度变化，被测侧低频力矩改变加载工况。以传感器截面为边界，对被测侧的「力矩指令减去传递力矩」做拟合。

## 安装与编译

需要 Python 3.10 或更新版本、CMake 3.20 或更新版本、C++17 编译器和 yaml-cpp 开发库。运行 Python 测试还需要 pytest，构建原生测试需要 GTest。

```bash
python -m pip install -e .
cmake -S . -B build/native -DBUILD_TESTING=ON
cmake --build build/native --parallel
ctest --test-dir build/native --output-on-failure
cmake --install build/native --prefix build/installed
```

Ubuntu 使用 SocketCAN。先按 CAN 适配器的说明安装驱动并配置接口。Windows 使用 Visual Studio C++ 开发环境和 Kvaser CANlib SDK，配置命令需要指定 SDK 头文件和 x64 库的实际位置。

```powershell
python -m pip install -e .
cmake -S . -B build/native -DBUILD_TESTING=ON -DMOTOR_CONTROL_ENABLE_SOCKETCAN=OFF -DMOTOR_CONTROL_ENABLE_KVASER=ON -DKVASER_CANLIB_INCLUDE_DIR="C:/path/to/canlib/include" -DKVASER_CANLIB_LIBRARY="C:/path/to/canlib/x64/canlib32.lib"
cmake --build build/native --config Release --parallel
ctest --test-dir build/native -C Release --output-on-failure
cmake --install build/native --config Release --prefix build/installed
```

Kvaser 的库文件名和路径以安装的 SDK 为准。只做离线拟合或分析时，安装 Python 包即可。

## 实验流程

命令在仓库根目录执行，按数据采集、离线辨识、补偿对照测试的顺序进行。以下示例使用相同的 `run_01` 关联三个阶段的数据。

### 1. 采集数据

先复制 `src/experiment/config/jmcu_collect.yaml`，按实际模组填写 `backend`、`interface` 或 `channel`、节点和 CAN ID、激励、限幅及增益。Windows 选择 `backend: kvaser` 并填写 Kvaser 通道号。示例参数来自既有实验，需按自己的电机和台架重新确认。以下命令中的配置路径应替换为调整后的文件路径。

采集配置使用同一 CAN 通道控制被测电机和对拖电机：

- 被测电机使用 MIT 前馈力矩控制，`Kp` 和 `Kd` 均为零；力矩是单频正弦信号，频率和幅值由 `excitation_frequencies_hz`、`excitation_amplitudes_nm` 指定，每项各填一个值。
- 对拖电机使用 MIT 速度闭环：`Kp = 0`，`Kd = drag_kd`，目标速度是 `drag_frequencies_hz` 和 `drag_amplitudes_rad_s` 指定的多频正弦之和。令速度误差为 `e = 目标速度 - 实际速度`，MIT 的速度项提供 `drag_kd * e`，前馈力矩提供 `drag_ki * ∫e dt + drag_error_derivative_gain * de/dt`。微分经过一阶滤波，积分力矩限幅由 `drag_integral_limit_nm` 设置。

示例中的节点、CAN ID、速度轨迹、增益和限值都需要按实际设备核实，不能把通过预检视作台架能力已确认。`drag_kd`、积分限幅、速度、力矩和温度限值必须为正，`drag_ki` 和微分增益可以为零。两台电机的节点和收发 ID 必须互不冲突。对拖速度正方向以其自身编码器方向为准，联轴后的相对正方向需在台架上确认。

两份采集模板采用同一条单电机已验证的 40 秒多正弦速度轨迹。频率为 `[0.2, 0.5, 1.0, 2.0, 3.0]` Hz，对应幅值为 `[0.625, 0.500, 0.375, 0.250, 0.125]` rad/s，各分量初相位为零，合成参考速度峰值约为 1.43 rad/s。正式采集复用这条轨迹，不包含单电机 5 分钟长测所用的周期反号和微小居中补偿。

#### 接手试验时的加载顺序

1. **先跑零力矩基准。** 可使用 [零力矩基准配置](src/experiment/config/jmcu_collect_zero.yaml)，也可从已经校准的台架配置复制一份；核对 `drag_enabled: true`、`excitation_amplitudes_nm: [0.0]`、`excitation_kp: 0`、`excitation_kd: 0`，保留一个正的力矩频率值和计划采用的对拖多正弦速度轨迹。被测电机保持使能并接受零力矩指令，由对拖电机带动。用独立的 `run-id`，例如 `zero_01`。先做预检，短跑确认方向、传感器零点及时间同步，再采完整基准。
2. **从小幅值逐级加负载。** 复制基准配置，每档只提高被测侧 `excitation_amplitudes_nm`，初始保持同一条对拖速度轨迹和低频力矩频率。每档新建 `run-id` 并保留配置快照。若最终计划是 50 N·m 的正弦力矩幅值，先核对电机、减速器、联轴器、传感器以及对拖驱动和制动可用力矩，再决定能否逐步达到该幅值。各档核对实际速度误差、对拖目标及反馈力矩、积分限幅、驱动饱和和回归矩阵的秩与归一化条件数。
3. **按实际负载重整定速度环。** 两份模板已同步单电机验证过的 `drag_kd: 16`、`drag_ki: 0.1`、`drag_error_derivative_gain: 0`，并沿用单电机试验的 `drag_integral_limit_nm: 0.3`。这些值只作双机台架的起点，加载后需复核跟踪和力矩余量。各负载档先检查比例项 `drag_kd` 对跟踪和振荡的影响，再按偏差调整 `drag_ki` 和 `drag_integral_limit_nm`；需要时最后调整滤波微分项。每次只改一项，并在相同轨迹和负载下复测。保留最后一组参数和验证误差。
4. **大负载时验证额外力矩前馈。** YAML 中的 `drag_load_feedforward_gain: 0.0` 表示关闭，零力矩基准和正式采集模板均默认关闭。设为非零有限值即可开启，程序将 `drag_load_feedforward_gain × τ_test,cmd` 加到对拖电机的 MIT 前馈，并在 CSV 的 `drag_load_feedforward_nm` 列单独记录。两轴正方向一致时通常先用小的负值试跑，例如 `-0.1`，实际正负号用小幅加载和传感器确认；若方向相反，符号也要换。前馈来自被测侧控制指令，开启本项不需要接入外置传感器。程序预检前馈峰值，并在运行中检查总前馈和含速度比例项的总目标力矩，超出 `drag_max_torque_nm` 时停机。逐级加载时仍须留出对拖侧加减速的力矩余量。正式辨识继续使用同步实测的传感器力矩，按 `τ_test,cmd − τ_sensor` 拟合。

上台架前确认模组固定、允许行程、接线和独立急停，停止同一总线上的其他发帧程序。先做不连接设备的预检。

```bash
jointsysid collect --native-bin-dir build/installed/bin --run-id run_01 --config src/experiment/config/jmcu_collect.yaml --dry-run
```

确认配置和台架条件后，运行采集：

```bash
jointsysid collect --native-bin-dir build/installed/bin --run-id run_01 --config src/experiment/config/jmcu_collect.yaml
```

采集数据保存在 `src/data/runs/run_01/raw/raw_measurements.csv`。程序记录电机位置、速度、反馈力矩、MIT 指令参数和按采样反馈计算的 MIT 目标力矩。`sensor_torque_nm` 是外置扭矩传感器的记录列：尚未接入传感器时为空，必须先填入对应采样的真实值，才能辨识和分析残差。

辨识采集在收到两台电机的有效反馈并使能后直接进入激励，记录数据中的 `phase` 均为 `excitation`。`duration_s` 是激励采集时长。旧的辨识采集配置如含 `settle_time_s`、`hold_kp` 或 `hold_kd`，需删除这些字段。已有旧数据若含 `hold` 行，辨识前仍需自行筛掉；离线辨识不会按 `phase` 自动筛选。

当前不实现传感器通信。后续接入时，可实现 [TorqueSensor 接口](src/experiment/native/torque_sensor.hpp)，将实例注入采集或补偿测试程序；每次采样调用 `readTorqueNm()`，返回值写入该行，返回 `std::nullopt` 时保持空白。也可以先按采样行一一对应，将传感器值填入 CSV 的 `sensor_torque_nm` 列。禁止把缺失值填成零或把电机反馈力矩当作传感器读数。记录接口本身不增加传感器时间戳，也不保证两路数据严格同步，行对应关系和采样延迟需在台架接入时确认。

### 2. 离线辨识

确认采集文件中的传感器力矩数据完整后，使用离线配置进行辨识，并生成信号图和拟合残差图：

```bash
jointsysid identify --run-id run_01 --config src/experiment/config/offline_identification.yaml
jointsysid analyze --run-id run_01
```

已有 CSV 可通过 `jointsysid identify --run-id run_01 --config src/experiment/config/offline_identification.yaml --input /path/to/raw_measurements.csv` 导入。分析同一外部文件时也需给 `analyze` 指定 `--input`。CSV 必须有完整的目标力矩和传感器力矩列，旧 CSV 缺少这些数据时不能直接按新模型辨识。

默认辨识用普通最小二乘。需要复算原有带非负约束的正则化结果时，在 `identify` 命令后加 `--solver nonnegative`。检查 `valid`、回归矩阵秩、条件数、有效样本和验证误差。参数代表台架上的等效动力学，需要结合实际负载和转矩反馈来源判断，再用于训练。

辨识结果保存在 `src/data/runs/run_01/identification/result.json` 和 `result.yaml`，分析图保存在 `analysis/`。补偿测试默认读取同一次运行的 `result.json`。

### 3. 补偿对照测试

确认辨识结果有效后，复制并按实际台架调整 `src/experiment/config/jmcu_compensation.yaml`，使用同一个配置及参数文件分别进行 OFF 与 ON 试验。命令中的配置路径应替换为调整后的文件路径。补偿程序要求三个辨识参数均为有限的非负值；如果普通最小二乘产生负参数，应先检查数据和模型，不要直接用于补偿。先运行两种模式的预检，确认模型和开关状态。

补偿测试不设初始保持阶段，使能后直接给定低频正弦输出力矩目标，MIT 的 `Kp` 和 `Kd` 为零。OFF 时发送目标力矩；ON 时发送目标力矩与补偿力矩之和。补偿量使用被测电机反馈速度，以及对新反馈速度按接收时间微分并经一阶滤波得到的加速度，首次加速度估计为零。采集频率和滤波时间常数需要结合实际反馈验证。旧补偿配置若含 `settle_time_s`、`position_amplitude_rad`、`kp` 或 `kd`，需改用新的力矩测试配置。

```bash
jointsysid compensate --native-bin-dir build/installed/bin --run-id run_01 --config src/experiment/config/jmcu_compensation.yaml --mode off --dry-run
jointsysid compensate --native-bin-dir build/installed/bin --run-id run_01 --config src/experiment/config/jmcu_compensation.yaml --mode on --dry-run
```

确认试验条件后，分别执行两次测试：

```bash
jointsysid compensate --native-bin-dir build/installed/bin --run-id run_01 --config src/experiment/config/jmcu_compensation.yaml --mode off
jointsysid compensate --native-bin-dir build/installed/bin --run-id run_01 --config src/experiment/config/jmcu_compensation.yaml --mode on
```

两次测试需要保持目标力矩信号、负载和其他配置一致；由台架人员确认对拖电机失能。程序将数据写到独立目录并检查配置和参数是否一致，记录目标力矩、补偿力矩、命令力矩、反馈速度、估计加速度和传感器力矩。传感器未接入时，对应列为空，需要后续按采样行补齐真实传感器数据。

两次试验完成、传感器数据补齐后，运行 `jointsysid analyze --run-id run_01 --overwrite`，查看 `analysis/compensation_comparison.json` 中目标力矩减传感器力矩的均方根、平均绝对误差和最大绝对误差，以及 `analysis/compensation_torque_comparison.png` 对照图。中止的实验不会用于对照。

### 采集和补偿的时序检查

- 主 CSV 的 `timestamp_s` 是控制循环入口时间，`feedback_received_timestamp_s` 是软件接受反馈的时间。新增的 `command_submit_begin_s`、`command_submit_end_s` 包围命令更新调用；采集还记录对拖侧对应的提交和反馈时间。传感器读取有独立的调用前后时间列。这些列均使用同一主机单调时钟和本次运行的相对起点，软件接受或提交的时间不等同于总线收发时间。
- Windows Kvaser 实机运行另存 `raw_measurements.can.csv` 或 `compensation_measurements.can.csv`。它分别记录 CANlib 写入调用、发帧确认（TX ACK）和原始收帧，保存 CAN ID、负载字节及适配器计数。用适配器的 tick 分析总线帧间隔，出现计数回卷时先展开。主机和适配器时钟不可直接相减。
- Windows 实验循环使用高分辨率等待。过期的采样时隙跳过，不补发。数据先缓存在内存，电机失能并关闭 CAN 后再落盘。命令未在底层看门狗时限内更新或反馈失效时，中止并保存日志；未放宽看门狗或反馈超时。若长测中止，应先区分主机循环、CAN 发帧和接收反馈的间隔，再复测。普通 Windows 调度无法保证每个周期都准时。

## 数据目录

每个 `run-id` 对应 `src/data/runs/<run-id>/`。采集输出位于 `raw/`，辨识输出位于 `identification/`，分析图位于 `analysis/`，补偿结果位于 `compensation/off/` 和 `compensation/on/`。重复采集或补偿试验使用新运行名，分析图可通过 `analyze --overwrite` 更新。配置快照、原始 CSV 和元数据一起保留。

辨识模型为 `τ_MIT - τ_load = Fc·sign(v) + B·v + J·a`，其中 `τ_MIT = τ_ff + Kp·(q_des - q) + Kd·(v_des - v)`，`τ_load` 为扭矩传感器测得的负载力矩，正方向与电机输出轴一致。采集列 `command_torque_nm` 是前馈项，`torque_nm` 是电机反馈力矩，二者均不等同于传感器力矩。传感器若报告负载对电机的反作用力矩，应先转换符号。`mit_target_torque_nm` 是依据发送指令和读取反馈计算的目标值，不保证等于电机实际产生的力矩：驱动饱和、内部限幅及跟踪误差都会影响辨识。

加速度由速度经 Savitzky–Golay 滤波微分得到。`Fc`、`B` 和 `J` 依次为库仑摩擦、粘性阻尼和传感器与驱动力矩测量截面之间的等效惯量；对拖台传感器安装位置不同，模型包含的部件也不同。新采集的 `timestamp_s` 为循环入口实测时间，离线微分遇到非均匀采样时先将速度插值到均匀时间网格，再将估计加速度映射回原样本时间。结果报告重复反馈时间和最大反馈间隔。底层 NPZ 导入仍接受用户预先计算的拟合目标，使用者必须自行保证其含义为目标力矩减负载力矩。

## 开发与验证

```bash
python -m pip install pytest
python -m pytest src/identification/test src/experiment/test/test_cli.py
```

更换电机时实现 `src/motor/motor.hpp` 中的 `IMotor`，参考 `src/motor/jmcu_motor.cpp` 完成连接、MIT 命令、状态读取和停机。命令和状态使用 `motor_control` 类型，单位为弧度、弧度每秒和牛米。辨识只使用文件，电机驱动适配不会改变离线拟合接口。

本仓库从原部署工程的单模组工具迁移，协议、控制循环和拟合代码沿用既有实现。许可证见 [LICENSE](LICENSE)。
