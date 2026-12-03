# v24：OpenMV Yaw 仅显示（遥测监视）

日期：2026-12-03  
固件：`drehm-cyclone-rotor-v24-openmv-yaw-monitor-20261203`  
基线：v22 视觉悬停，不含 v23 的 yaw 控制

## 1. 本版目标

按要求只把 OpenMV 的 yaw 数据送到 RemoteMCU 工作台，**不加入运动控制**。本版保留 v22 的 x/y/height 视觉悬停逻辑，但不使用 OpenMV yaw 修改航向或电机。

v23 的 tag-yaw 控制未进入本版控制链；本版只做显示和记录。

## 2. 遥测映射

波形通道：

| 通道 | 内容 | 单位 |
|---:|---|---|
| 28 | OpenMV 标签 X | m |
| 29 | OpenMV 标签 Y | m |
| 30 | OpenMV 垂直高度 H | m |
| 31 | OpenMV `imageYaw`（图像右方向在 tag 平面） | ° |

状态卡（普通模式）：

| 状态 | 内容 | 单位 |
|---:|---|---|
| 52 | OpenMV confidence | 0–1 |
| 53 | OpenMV pose tilt（光轴相对 tag 法线） | ° |

波形窗口标题改为 `OpenMV 标签 X / Y / H 与 imageYaw`。在自旋/制动/归并模式，状态 52/53 恢复原有的目标推力轴变化速度/超速计时含义。

## 3. 坐标系与极性

OpenMV 协议定义：

- 位置原点为相机光心；
- `imageYaw` 是图像右方向在 tag 平面上的角度；
- tag 平面 `+X` 为面向 tag 时的右侧，`+Y` 为 tag 上边缘方向；
- 按 OpenMV 工程，`imageYaw` 正方向为俯视逆时针（左）。

本版只显示原始 `imageYaw`，不在飞控中做 `target-current`、限幅或速率控制。可以先通过旋转机体/标签确认：

- 左转/逆时针时 `imageYaw` 的变化符号；
- 右转/顺时针时的变化符号；
- 相机绕光轴安装方向是否与图像上方=机体前方一致；
- 标签倾斜、相机倾斜时 `imageYaw` 与 `tilt` 的耦合。

## 4. 参数和状态数量

- 参数：126（与 v22 相同，没有新增 yaw 参数）；
- 波形：32；
- 状态：59；
- `vision_hover_enable` 默认仍为 0。

## 5. 构建

```text
build/cyclone-v24-openmv-yaw-monitor-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
SHA-256: 6c552d244014a1a97f129f9c00fbf056a11c3f5b3a11a9746396276cc77aff4f
```

未完成实机验证：OpenMV 与飞控之间 yaw 符号/轴向/安装外参仍需现场确认；本版不把该数据用于控制。
