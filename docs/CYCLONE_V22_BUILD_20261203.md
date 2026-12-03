# Cyclone Rotor v22 OpenMV 视觉悬停候选固件

日期：2026-12-03  
目标板：Teensy 4.0  
编译命令：

```text
arduino-cli compile --fqbn teensy:avr:teensy40 \
  --build-path build/cyclone-v22-openmv-hover-20261203 \
  Versions/dRehmFlight_Teensy_BETA_1.3
```

## 固件身份

```text
build_id: drehm-cyclone-rotor-v22-openmv-hover-20261203
参数数目：126
波形通道：32
状态卡：59
OpenMV UART：Serial4 RX16/TX17 @ 460800 8N1
遥控按钮：CRSF CH9，>=1700 us
```

## 编译结果

```text
FLASH: code 100976, data 14520, headers 8404
RAM1:  variables 36640, code 98856, padding 32216
RAM2:  variables 12416
```

HEX：`build/cyclone-v22-openmv-hover-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex`

SHA-256：

```text
bd3232f79b3472b490d162c3b5fbe14d7d79942dec5362a3c992a64426e6a262
```

## 已完成的离线验证

- 28 个主机 C++ 测试通过 ASan/UBSan；
- OpenMV 68 字节帧 CRC、版本/类型、Tag ID、有限浮点、四元数、序号丢帧和丢字节重新同步通过；
- CRSF 解析扩展到 16 通道，CH9 可作为视觉悬停按钮；
- 视觉悬停 Arming/Active/Lost/Cancelled、目标锁存、横向/高度修正、人工接管和自旋旁路通过；
- Teensy 4.0 编译成功。

## 尚未宣称完成的验证

- 尚未在真实 OpenMV 与 Teensy 之间通电接线验证；
- 尚未确认相机到机体的实际外参和横向修正方向；
- 尚未做带桨飞行悬停；
- 尚未把视觉参数 120=1 写入实机；
- 300 RPM 不在本固件的验证边界内。

第一次上机前必须执行 `docs/CYCLONE_OPENMV_VISION_HOVER_20261203.md` 的断桨串口、按钮、视觉丢失、自旋旁路和普通模式低风险流程。
