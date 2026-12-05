# JMCU 固定 ID 协议说明

当前首个电机节点配置为：标准数据帧、DLC 8、1 Mbps，控制 ID `0x002`，反馈 ID `0x006`。只采用原 Excel/DBF 中的固定 ID 模式。

本实现依据本地资料：

- `1.9.2 参考资料/002 设备相关/05 电机/协议DBF/协议DBF/客户版定制CAN协议20260718_JMCU.xlsx`
- `1.9.2 参考资料/002 设备相关/05 电机/协议DBF/协议DBF/JMCU_20260718_2.dbf`

## 控制帧位布局

```text
B0: enable[7], set_zero[6], position[13:8]
B1: position[7:0]
B2: speed[11:4]
B3: speed[3:0], kp[11:8]
B4: kp[7:0]
B5: kd[11:4]
B6: kd[3:0], torque[11:8]
B7: torque[7:0]
```

黄金测试向量：原始字段 `position=0x1234, speed=0xABC, kp=0xDEF, kd=0x456, torque=0x789, enable=1` 编码为：

```text
92 34 AB CD EF 45 67 89
```

安全失能帧使用位置中值 `0x1FFF`、速度/转矩中值 `0x800`、零增益、`enable=0`、`set_zero=0`：

```text
1F FF 80 00 00 00 08 00
```

## 反馈帧位布局

```text
B0: error_code[5:0], actual_state[1:0]
B1..B2[7:2]: angle[13:0]
B2[1:0]..B4[7:6]: speed[11:0]
B4[5:0]..B5[7:2]: torque[11:0]
B5[1:0]..B6[7:6]: error_rank[3:0]
B6[5:0]..B7[7]: motor_temperature[6:0]
B7[6:0]: mos_temperature[6:0]
```

黄金测试向量 `55 48 D2 AF 1E 26 AA E6` 解码为：状态 `1`、错误码 `0x15`、角度 `0x1234`、速度 `0xABC`、转矩 `0x789`、错误等级 `0xA`、电机温度原始值 `0x55`、MOS 温度原始值 `0x66`。

## 物理量换算

```text
position = -12.5 + raw * 0.0015259720441922 rad
speed    = -14.0 + raw * 0.0068359375 rad/s
torque   = -200.0 + raw * 0.09768 Nm
kp       = raw * 0.1220703125
kd       = raw * 0.031005859375
temp     = -40.0 + raw * 2.0 degC
```

电机温度原始值为 `0` 表示该值不可用，API 返回 `std::nullopt`；MOS 温度独立解码，原始值 `0` 仍按 `-40 degC` 处理。
