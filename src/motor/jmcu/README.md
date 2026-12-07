# JMCU 通信实现

此目录保留 JMCU CAN 协议、单电机会话、总线收发和 SocketCAN/Kvaser 后端。JointSysID 通过上层 [单电机接口](../motor.hpp) 和 [JMCU 适配](../jmcu_motor.cpp) 使用本库。

从仓库根目录按 [JointSysID 使用说明](../../../README.md) 构建和运行测试。协议编码细节见 [协议说明](docs/protocol-notes.md)。
