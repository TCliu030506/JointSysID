# JointSysID 独立运行实现计划

> 执行 agent 按任务顺序实施并勾选步骤。单 agent 执行时采用 superpowers:executing-plans，只有明确采用多 agent 执行时才采用 superpowers:subagent-driven-development。

**目标**　让普通 Windows 和 Ubuntu 电脑使用当前 JMCU 模组完成单电机采集、最小二乘拟合、结果分析和补偿开关对照。

**架构**　仓库分为 `experiment`、`identification`、`motor`、`data`。保留 C++ 实验循环与通信库，由 Python CLI 调用原生程序和离线拟合。

**技术栈**　Python 3.10+、现有 NumPy/SciPy/PyYAML/Matplotlib、C++17、CMake 3.20+、yaml-cpp、现有 SocketCAN 和 Kvaser CANlib 后端。C++ 测试沿用 GTest，Python 测试沿用 pytest。

**设计**　[JointSysID 独立单关节实验工具设计](../specs/2026-12-05-jointsysid-standalone-design.md)

## 全局约束

- 执行位置为 `/home/liutiancheng/Lab_WS/JointSysID`，保留用户已有改动。当前 `.gitignore` 已有本地编辑，避免覆盖或混入无关提交。原 RAITDOG 部署工作区只作为对照。
- 移植以现有采集、补偿、JMCU 通信和离线核心为基线。避免重写控制循环、量化规则、拟合预处理或文件格式。采样发送周期继续可配置，首轮实测使用现有配置的 2 ms 作为对照记录。
- 首版只交付 JMCU。Ubuntu 使用 SocketCAN，Windows 优先使用已有 Kvaser CANlib。Windows 适配器及驱动由实际验收设备确定。无设备时仍完成可验证的构建和模拟检查，并记录实机验收缺项。
- 执行软件测试时使用临时目录、回放或假电机。实机运动只在台架操作员具备独占总线、限位和独立急停时验收。结果明确区分构建、无硬件测试与实机测试。
- 公共仓库仅纳入源码、示例配置和合成小样本。历史实机 CSV 在本机只读验证，保留现有 Apache-2.0 许可和来源。

## 文件映射

| 当前文件或目录 | 最终落点 | 改动 |
| --- | --- | --- |
| `src/libraries/motor_control/` | `src/motor/jmcu/` | 保留协议、会话、总线、传输后端和测试。 |
| `src/tools/raitdog_parameter_identification/src/single_module_*` | `src/experiment/native/` | 保留循环和原 CLI 参数，接入同一个单电机接口。 |
| `src/tools/raitdog_parameter_identification/raitdog_identification_core/` | `src/identification/raitdog_identification_core/` | 保留导入名及数据格式，加入普通最小二乘选项。 |
| 原辨识和补偿绘图脚本 | `src/experiment/identify_from_file.py`、`src/experiment/plot_compensation_result.py` | 将现有入口改为可从 Python 调用，复用文件读写和绘图。 |
| 原单模组 YAML、测试 | `src/experiment/config/`、`src/experiment/test/`、`src/identification/test/` | 保留测试覆盖，使用跨平台临时路径。 |
| 新文件 | `CMakeLists.txt`、`pyproject.toml`、`src/experiment/cli.py`、`src/motor/{motor.hpp,jmcu_motor.cpp,channel_lock.hpp,channel_lock.cpp}` | 根构建、安装入口和设备边界。 |

迁移顺序以可验证为先。前四个任务可让新入口暂时引用旧目录，第五个任务用 `git mv` 收口并更新引用，避免长期保留两套实现。

## 重点回归

| 场景 | 归属任务 |
| --- | --- |
| 原 CSV 没有元数据，仍能复算并明确标记未知来源 | 1 |
| OLS 与原非负拟合的结果、求解器标识和无效标志一致可解释 | 1 |
| 两个实验同时竞争同一通道，第二个在打开 CAN 前失败 | 2 |
| 反馈过期、电机故障、记录失败或中断后没有继续发送运动命令 | 3 |
| 路径含空格或中文，以及补偿结果不合格时的预检 | 4 |

## 任务 0　建立迁移基线

- [ ] 记录当前分支、工作区改动和 `git rev-parse HEAD`。只读确认原始 Python 测试和旧独立采集程序可用，记录当前行为和已知失败。
- [ ] 在临时构建目录执行旧的独立采集构建，启用 `RAITDOG_IDENTIFICATION_BUILD_TESTS`。运行 CTest 和既有采集配置的 `--dry-run`，保存输出供任务 3 对照。
- [ ] 用合成数据和本机已有的一份历史 CSV 分别记录现有拟合的输出字段、样本数和参数。实机 CSV 全程留在本地。

## 任务 1　先交付可独立使用的离线辨识

**改动**　现有 `raitdog_identification_core/{types,estimator,io,signal}.py`、`scripts/identify_from_file.py`，以及根 `pyproject.toml`。先保持原模块导入名。

**接口**　保留 `fit_joint(velocity_rad_s, acceleration_rad_s2, torque_nm, config)` 和原批量入口。为 `IdentificationConfig` 增加末尾字段 `solver`，允许 `ols` 与 `nonnegative`。程序内部历史调用的缺省行为保留 `nonnegative`，新 `jointsysid identify` 缺省传入 `ols`。将旧脚本改为可调用的 `main(argv: Sequence[str] | None = None) -> int`，保留原直接运行方式。

- [ ] 在现有估计器和 IO 测试中补三个回归。构造满秩数据 `tau = 0.8*sign(v) + 0.3*v + 0.12*a`，检查无噪声 OLS 参数在绝对误差 `1e-9` 内。构造秩不足数据检查 `valid=false`。构造含显著负系数的数据检查保留原估计值、输出警告且 `valid=false`。运行新增用例，确认实现前缺失预期功能。
- [ ] 在原回归矩阵上调用 `numpy.linalg.lstsq` 实现 OLS，沿用死区、分割、滤波与现有误差计算。OLS 不读取正则项参与求解，非负分支保持原有 `lsq_linear` 路径。结果保留 `joints.<name>.parameters`，追加 `metrics.regressor_rank`（旧结果允许缺省）和实际求解器标记。无效拟合仍保存诊断，沿用退出码 2。
- [ ] 复用现有 CSV 列映射与 NPZ 入口。读取旧 CSV 时允许缺少 `metadata.json`。分别保留计划采样时间和反馈时间，使用现有均匀时间轴计算加速度，在结果元数据记录时间轴选择、重复反馈时间戳数和最大反馈间隔。仅在反馈时间戳存在时计算后两项。新记录的转矩来源和轴侧一路传到结果，旧记录以 `unknown` 标记。
- [ ] 用干净 Python 环境安装根包并运行原 Python 测试。在 Ubuntu 和 Windows 用同一合成 CSV 分别跑 OLS 和非负模式，检查三参数与结果字段。历史 CSV 只需在本机与基线复算对照。只提交离线实现和回归测试。

## 任务 2　复用 JMCU 通信并提取单电机接口

**新增**　`src/motor/motor.hpp`、`src/motor/jmcu_motor.cpp`、`src/motor/channel_lock.hpp`、`src/motor/channel_lock.cpp` 和对应测试。底层继续使用现有 `motor_control`。

**接口**　`IMotor` 提供 `connect()`、`enable()`、`sendMitCommand(const MotorCommand&)`、`readState() const`、`disable()`、`close() noexcept`、`health() const` 和 `lastError() const`。命令、状态和健康字段复用现有 C++ 值类型。读取状态返回 `std::optional<MotorState>`，上层不用传 CAN ID。实际工厂接收一个节点的配置，适配内部持有 `MotorBus` 和节点号。供测试的 runner 构造参数接收 `std::unique_ptr<IMotor>`。

- [ ] 增加测试，覆盖同一通道二次连接被拒绝、关闭后可重开、离线无反馈、`sendMitCommand` 的五个量完整传递，以及停用连续性检查时反馈超时失能策略仍保持启用。
- [ ] 用本机后端工厂复用 `makeSocketCanTransport()` 或 `makeKvaserTransport()`。连接配置保留 `interface`、`bitrate`、节点、命令 ID 和反馈 ID，增加 `backend: socketcan | kvaser` 与 Kvaser 的数值 `channel`。未指定后端时沿用本机构建启用的默认值。明确按字段初始化 `MotorConfig`。当前两个 runner 的位置式初始化把连续性开关填进了 `disable_on_feedback_timeout` 字段，提取时修正并由测试覆盖。
- [ ] 由 `motor` 持有通道锁，按后端与通道标识，在打开设备前获取。Linux 复用 `flock`；Windows 使用本机命名互斥量的非阻塞获取。两边释放时机覆盖正常关闭、打开失败和析构。失败信息包含接口或通道，保留操作系统错误原因。
- [ ] 跑现有协议、会话、总线及新增接口测试。编译原库测试时将 SocketCAN 发送重试测试的头文件搜索路径补到 `src/transport`，不用关闭整套测试绕过。仅提交设备接口、构建修复和测试。

## 任务 3　保留两个实验循环并用根 CMake 构建

**改动**　根 `CMakeLists.txt`，现有 `single_module_identification.cpp`、`single_module_compensation.cpp`、各自入口与测试。CMake 能配置 `MOTOR_CONTROL_ENABLE_SOCKETCAN` 和 `MOTOR_CONTROL_ENABLE_KVASER`，实验目标链接单电机适配和 yaml-cpp，保持现有目标名 `single_module_identification` 与 `single_module_compensation_test`。原生程序安装至 `bin/`。

- [ ] 在现有 runner 测试加入假电机场景，验证预检不连接，过期反馈、电机故障、命令发送失败和文件写入失败进入中止，停止后不再下发运动目标并尝试失能。模拟中途停止时检查关闭设备及中止原因。
- [ ] 把两个 runner 的 `addMotor/open/getState/setCommand/disable/close` 调用换成任务 2 的接口。保留控制循环、转矩/轨迹公式、各 YAML 覆盖规则和 CSV 命名。移除 runner 重复通道锁，识别器的目录操作改用 C++17 `std::filesystem`，测试路径改为 `temp_directory_path()` 下的唯一目录。
- [ ] 补偿的 C++ 程序保留数据输出，将原先依赖 `/proc/self/exe` 和 shell 的绘图启动移到 Python CLI。根构建禁用原库图形示例和 ament 探测。设置 `BUILD_TESTING=ON` 时构建两个 runner 的测试，缺少 GTest 要在配置时明确报错。
- [ ] 保留已有采样列并在运行目录写状态。启动和完成状态可区分，记录失败不报告成功。可写时记录命令和反馈时基、有效状态、转矩来源、单位和台架负载配置。日志太早无法创建时用退出状态和 stderr 说明。
- [ ] 在 Ubuntu 用默认 SocketCAN 构建并运行 CTest。在 Windows 的 VS 开发环境用本机 CANlib 头文件和 x64 库配置 Kvaser，运行同一套无真机测试。两平台对两个示例配置执行 `--dry-run`。不以单平台或无设备的结果替代 Windows 实机验收。提交原生程序和移植回归。

Ubuntu 的根构建验证命令如下。

```bash
cmake -S . -B build/native -DBUILD_TESTING=ON -DMOTOR_CONTROL_ENABLE_SOCKETCAN=ON
cmake --build build/native --parallel
ctest --test-dir build/native --output-on-failure
cmake --install build/native --prefix build/installed
```

Windows 使用同一根 CMake 入口。配置时设 `MOTOR_CONTROL_ENABLE_SOCKETCAN=OFF`、`MOTOR_CONTROL_ENABLE_KVASER=ON`，用 `KVASER_CANLIB_INCLUDE_DIR` 和 `KVASER_CANLIB_LIBRARY` 指到已安装 SDK。多配置生成器在构建、测试及安装命令中分别指定 `--config Release`、`-C Release`、`--config Release`。

## 任务 4　接通统一命令与补偿数据

**新增**　`src/experiment/cli.py`、`src/experiment/test/test_cli.py`。根包提供 `jointsysid = experiment.cli:main`。统一命令接收绝对或相对路径，路径基准为调用目录。使用 `--native-bin-dir` 显式指定原生程序位置并按平台使用可执行文件名。离线命令无需指定原生目录。

- [ ] 用假子进程添加四个命令的参数、目录和返回码测试，覆盖包含空格或中文的路径、旧结果导入、多关节结果未选择关节、结果无效或参数非有限数、已有结果目录被拒绝。
- [ ] 实现命令转发。采集、补偿用参数数组启动原生程序并保留退出码。Ctrl+C 请求原生程序走既有停机路径，待其退出再完成 CLI。分析复用现有 Matplotlib 绘图和报告数据，输入已有结果可重画，补偿图从相应 CSV 生成。
- [ ] 实现补偿的结果到参数转换。用 `joints.<name>.parameters` 读取 `coulomb_friction_nm`、`viscous_damping_nms_rad`、`equivalent_inertia_kgm2`，传给原生程序的 `--friction`、`--damping`、`--inertia`。单关节默认选唯一结果，多关节需 `--joint`。验收 ON/OFF 时要求同一结果文件、相同配置；OFF 传 `--no-compensation`，ON 显式覆盖配置中可能为 false 的补偿开关。可在原生参数解析加入 `--enable-compensation`，以命令行显式覆盖 YAML。
- [ ] `src/data/runs/<run_id>/` 下分别写 `raw/`、`identification/`、`analysis/` 和 `compensation/<on|off>/`。传给旧工具的子目录在启动前保持不存在，由原生程序创建，避免触发已有目录保护。相同运行 ID 可追加其他阶段，重复执行同一阶段返回明确提示。绘图发生在运动程序退出之后。
- [ ] 运行命令测试，并从根安装后的 CLI 验证离线拟合、重画以及两个原生程序的预检。提交 CLI、数据路由与命令测试。

作为使用和验收的目标接口，从仓库根目录执行：

```bash
jointsysid collect --native-bin-dir build/installed/bin --run-id run_01 --config src/experiment/config/jmcu_collect.yaml --dry-run
jointsysid identify --run-id run_01 --config src/experiment/config/offline_identification.yaml
jointsysid analyze --run-id run_01
jointsysid compensate --native-bin-dir build/installed/bin --run-id run_01 --config src/experiment/config/jmcu_compensation.yaml --mode off --dry-run
jointsysid compensate --native-bin-dir build/installed/bin --run-id run_01 --config src/experiment/config/jmcu_compensation.yaml --mode on --dry-run
```

默认输入分别为该运行下的 `raw/raw_measurements.csv` 与 `identification/result.json`。提供 `--input` 导入外部采集 CSV，提供 `--parameters` 使用其他运行的结果。`--mode off` 与 `--mode on` 均可使用同一份已确认参数。采集预检不会生成真实 CSV，离线命令使用实测或合成数据验收。

## 任务 5　收口目录、说明和交付验收

- [ ] 按文件映射迁移源码和测试，更新根 CMake、Python 包映射、文档链接和配置路径。确认整套新入口通过后，移除新主流程已替代的旧 ROS 2 包装、整机控制器、ament 插件和 Tronlong 部署内容。更新中文 README，写清本机依赖、四个命令、结果结构和 JMCU 适配参考。
- [ ] 从一份干净检出验证 Ubuntu 和 Windows 的构建与 Python 安装。Windows 若无 CANlib 环境先验收离线 Python 部分，并明确记录原生构建尚缺 SDK。测试示例和临时文件不得依赖原部署目录。
- [ ] 用同一 JMCU 模组按平台依次验证反馈、采集、离线拟合、带独立急停的停止验证、补偿 OFF/ON。保存设备与驱动型号、实测采样间隔和丢帧情况、两次补偿运行目录及拟合结果。缺设备时标出具体未验证项目，继续交付已完成部分。
- [ ] 对比迁移前后的历史 CSV 拟合和现有测试，确认原部署仓库无新增改动。运行 `git diff --check` 并检查待提交文件中没有实际试验数据。提交布局和文档收口。
