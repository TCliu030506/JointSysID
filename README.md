# JointSysID

JointSysID 是单关节模组台架工具，覆盖 JMCU 电机采集、最小二乘辨识、数据分析和摩擦前馈补偿对照。辨识核心以记录文件为输入，可在没有电机和 CAN 驱动的电脑上运行。

`experiment/` 提供命令、实验流程和示例配置，`identification/` 提供独立的数值拟合，`motor/` 实现电机接口和 JMCU 适配，`data/` 保存本地实验结果。当前 JMCU 后端支持 Ubuntu SocketCAN 和 Windows Kvaser CANlib，其他电机可实现 [单电机接口](motor/motor.hpp)。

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

命令在仓库根目录执行。先复制 `experiment/config/jmcu_collect.yaml` 和 `jmcu_compensation.yaml`，按实际模组填写 `backend`、`interface` 或 `channel`、节点和 CAN ID、激励、限幅及增益。Windows 选择 `backend: kvaser` 并填写 Kvaser 通道号。示例参数来自既有实验，需按自己的电机和台架重新确认。

上台架前确认模组固定、允许行程、接线和独立急停，停止同一总线上的其他发帧程序。先做不连接设备的预检。

```bash
jointsysid collect --native-bin-dir build/installed/bin --run-id run_01 --config experiment/config/jmcu_collect.yaml --dry-run
```

确认配置和台架条件后，去掉 `--dry-run` 采集。程序记录名义采样时间、实际观察时间、反馈时间、位置、速度和转矩。然后辨识和分析。

```bash
jointsysid identify --run-id run_01 --config experiment/config/offline_identification.yaml
jointsysid analyze --run-id run_01
```

已有 CSV 可通过 `jointsysid identify --run-id run_01 --config experiment/config/offline_identification.yaml --input /path/to/raw_measurements.csv` 导入。分析同一外部文件时也需给 `analyze` 指定 `--input`。旧 CSV 可读，未知的转矩来源和轴侧会标记为 `unknown`。

默认辨识用普通最小二乘。需要复算原有带非负约束的正则化结果时，在 `identify` 命令后加 `--solver nonnegative`。检查 `valid`、回归矩阵秩、条件数、有效样本和验证误差。参数代表台架上的等效动力学，需要结合实际负载和转矩反馈来源判断，再用于训练。

## 补偿对照

确认辨识结果有效后，使用同一个配置及参数文件分别进行 OFF 与 ON 试验。先运行两种模式的预检，确认模型和开关状态。

```bash
jointsysid compensate --native-bin-dir build/installed/bin --run-id run_01 --config experiment/config/jmcu_compensation.yaml --mode off --dry-run
jointsysid compensate --native-bin-dir build/installed/bin --run-id run_01 --config experiment/config/jmcu_compensation.yaml --mode on --dry-run
```

确认试验条件后分别去掉 `--dry-run`。两次测试需要保持轨迹、增益、负载和其他配置一致。程序将两次数据写到独立目录并检查配置和参数是否一致。补偿控制使用位置跟踪与辨识参数计算的前馈转矩，试验完成后生成位置和速度跟踪图。

两次试验完成后运行 `jointsysid analyze --run-id run_01 --overwrite`，在 `analysis/compensation_comparison.json` 查看两次位置误差、速度误差和反馈转矩的均方根值。

## 数据目录

每个 `run-id` 对应 `data/runs/<run-id>/`。采集输出位于 `raw/`，辨识输出位于 `identification/`，分析图位于 `analysis/`，补偿结果位于 `compensation/off/` 和 `compensation/on/`。重复采集或补偿试验使用新运行名，分析图可通过 `analyze --overwrite` 更新。配置快照、原始 CSV 和元数据一起保留。

辨识模型为 `τ = Fc·sign(v) + B·v + J·a`，加速度由速度经 Savitzky–Golay 滤波微分得到。`Fc`、`B` 和 `J` 依次为库仑摩擦、粘性阻尼和输出轴等效惯量。回归使用名义采样时间，结果同时报告重复反馈时间和最大反馈间隔。

## 开发与验证

```bash
python -m pip install pytest
python -m pytest identification/test experiment/test/test_cli.py
```

更换电机时实现 `motor/motor.hpp` 中的 `IMotor`，参考 `motor/jmcu_motor.cpp` 完成连接、MIT 命令、状态读取和停机。命令和状态使用 `motor_control` 类型，单位为弧度、弧度每秒和牛米。辨识只使用文件，电机驱动适配不会改变离线拟合接口。

本仓库从原部署工程的单模组工具迁移，协议、控制循环和拟合代码沿用既有实现。许可证见 [LICENSE](LICENSE)。
