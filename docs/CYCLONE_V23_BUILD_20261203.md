# Cyclone Rotor v23 OpenMV Yaw 构建记录

日期：2026-12-03  
目标：Teensy 4.0 / DShot300 / 500 µs

## 固件

```text
build_id: drehm-cyclone-rotor-v23-openmv-yaw-20261203
参数：126
波形通道：32
状态卡：59
```

HEX：

```text
build/cyclone-v23-openmv-yaw-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```

SHA-256：

```text
cddf590c4d6ec91820cc0ece70d6176e947e9d405c7d7374b3a217efd44fb0b8
```

## 编译占用

```text
FLASH: code 102128, data 14520, headers 8276
RAM1:  variables 36672, code 100008, padding 31064
RAM2:  variables 12416
```

## 验证

- 28 个 C++ 主机测试通过（ASan/UBSan）。
- VisionHover yaw 捕获、正负方向、限幅、丢标签和打杆接管通过。
- NormalYawControl 视觉 yaw rate 请求和非法值拒绝通过。
- v23 profile、参数预设、预检测试通过。
- Teensy 4.0 编译成功。

## 未完成

- OpenMV `imageYaw` 实际符号和方向未在实机确认。
- 相机安装旋转/偏心未标定。
- 悬停中 yaw 保持、视觉丢失退出和 30/60 RPM 尚未实机验收。
- 300 RPM 不属于本固件边界。
