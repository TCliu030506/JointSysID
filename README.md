# JointSysID

JointSysID 是用于单关节模组台架实验的工具集，覆盖 JMCU 电机数据采集、最小二乘参数辨识和摩擦前馈补偿对照测试。辨识输出包括库仑摩擦、粘性阻尼和输出轴等效转动惯量，可用于设置仿真模型或辅助确定训练参数。

## 从哪里开始

| 手头条件 | 使用入口 |
| --- | --- |
| 已有采集 CSV，需要拟合参数 | 在开发电脑运行 Python 离线辨识。 |
| 有装好 JMCU 模组的台架，需要采集 CSV | 在 Linux 上编译 `single_module_identification`，用 SocketCAN 接入模组。 |
| 已有参数，需要验证补偿效果 | 使用 ROS 2 构建中的 `single_module_compensation_test`，分别做开启和关闭补偿的试验。 |

主要目录为 [JMCU 通信库](src/libraries/motor_control)、[参数辨识与补偿测试包](src/tools/raitdog_parameter_identification)、[Tronlong 编译与上传脚本](src/deploy/raitdog_rt_gateway)。参数辨识包也保留了原工程的 ROS 2 整机关节辨识入口。

## 离线辨识

在仓库根目录执行。需要 Python 3.10 或更新版本。先把实测 CSV 放到 `data/raw/run_01/`，或用 `--input` 指向其实际位置。

```bash
python3 -m pip install ./src/tools/raitdog_parameter_identification
python3 src/tools/raitdog_parameter_identification/scripts/identify_from_file.py \
  --config src/tools/raitdog_parameter_identification/config/motor_02_offline_identification.yaml \
  --input data/raw/run_01/raw_measurements.csv \
  --output-dir data/result/run_01 \
  --joint-names joint_01
```

示例配置使用 CSV 中的 `timestamp_s`、`velocity_rad_s` 和 `torque_nm`。程序由速度估计加速度，并以带非负约束的最小二乘拟合参数，同时提供拟合诊断。结果包括 `result.yaml`、`result.json` 和诊断图。检查有效样本数、条件数、验证误差和警告，并随结果记录转矩来源、参数所在轴和台架负载。

## 单模组采集

Linux 开发机需要 CMake 3.20 或更新版本、C++17 编译器和 `yaml-cpp` 开发包。从仓库根目录编译并做配置预检。

```bash
cmake -S src/tools/raitdog_parameter_identification/standalone -B build/single_module
cmake --build build/single_module -j
build/single_module/single_module_identification \
  --config src/tools/raitdog_parameter_identification/config/motor_02_identification.yaml \
  --output data/raw/run_01 --dry-run
```

`--dry-run` 只检查配置，不打开 CAN。上台架前，在配置副本中按实物核对接口、波特率、节点、收发 ID、激励和限幅，停止同一总线上的其他发帧程序，并确认机械固定和独立急停可用。预检和台架检查完成后，去掉 `--dry-run` 才会采集，输出为 `raw_measurements.csv` 和 `metadata.json`。ARM64 板端构建和部署见 [Tronlong 单电机操作手册](src/tools/raitdog_parameter_identification/docs/raitdog_tronlong_single_motor_identification_zh.md)。

## 补偿对照测试

当前补偿测试入口随 ROS 2 包构建。以下命令以 ROS 2 Humble 为例，需要已安装 `ros2_control` 开发依赖、`colcon` 和 `yaml-cpp`。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select motor_control raitdog_parameter_identification \
  --cmake-args -DMOTOR_CONTROL_ENABLE_SOCKETCAN=ON -DMOTOR_CONTROL_BUILD_TESTS=OFF
source install/setup.bash
ros2 run raitdog_parameter_identification single_module_compensation_test \
  --config src/tools/raitdog_parameter_identification/config/motor_01_compensation_test.yaml \
  --dry-run
```

把同一模组的辨识结果填进补偿测试配置副本。保持轨迹、PD 增益和负载一致，分别运行补偿关闭与开启的试验，并指定不同的输出目录。对照跟踪误差及运动表现，操作方法见 [单模组前馈补偿测试说明](src/tools/raitdog_parameter_identification/docs/single_module_compensation_test.md)。

## 许可证

[Apache-2.0](LICENSE)
