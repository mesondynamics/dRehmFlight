# v23：OpenMV AprilTag Yaw 反馈

日期：2026-12-03  
固件：`drehm-cyclone-rotor-v23-openmv-yaw-20261203`  
基线：v22 `drehm-cyclone-rotor-v22-openmv-hover-20261203`

## 1. 本版增加什么

v22 已经接收 OpenMV 的 x/y/height/confidence，并在 CH9 视觉悬停模式下做位置修正。v23 在此基础上增加 **AprilTag 相对 yaw 保持**：

- 进入视觉悬停 `Active` 时，记录当前 OpenMV `imageYawDeg` 作为目标 yaw；
- 每帧计算 `wrap(targetYaw - imageYaw)`；
- 通过普通模式的 Yaw 角速度环输出 `visionYawRateDps`；
- 只在 `FlightMode::Normal` 且视觉悬停 `Active` 时生效；
- 进入 Spin/Braking/Aligning、SA cut、IMU/控制故障、视觉丢失或飞手明显打杆时立即退出；
- 不改变 v22 的 x/y/height 修正链路。

`imageYawDeg` 是 OpenMV 图像右方向在 tag 平面上的角度。按 OpenMV 工程定义，正方向为俯视逆时针（左），与飞控正 Yaw 一致。

## 2. 控制结构

```text
OpenMV imageYaw
  -> wrap(targetYaw - imageYaw)
  -> clamp(±45 deg)
  -> rate = error * 1.0 /s, clamp(±15 deg/s)
  -> rate slew 20 deg/s^2
  -> NormalYawControl ordinary-mode rate loop
  -> physical yaw allocator / servo
```

默认参数是编译期常量：

```text
yawGainPerSecond = 1.0
maxYawRateDps    = 15
maxYawErrorDeg   = 45
yawSlewDps2      = 20
```

本版不增加 RMP 参数数量，仍为 126 项。若后续需要实机调参，再增加独立参数并更新 profile。

## 3. 遥测映射

为保持 59 个状态帧的非阻塞 USB 上限，v23 在普通模式复用状态 52/53：

- 状态 52：OpenMV yaw 误差（°）
- 状态 53：OpenMV yaw 速率目标（°/s）

在自旋/制动/归并模式，52/53 恢复原义：

- 52：目标推力轴变化速度（°/s）
- 53：超速计时（s）

波形通道 28–31 仍为 OpenMV x/y/height/confidence。

## 4. 上机限制

- yaw 反馈仅在视觉悬停 `Active` 时生效；
- 参数 120 `vision_hover_enable` 默认仍为 0；
- 首次测试必须先确认 `imageYaw` 随机体左转增加、右转减小；
- 如果方向相反，必须先改映射，不能直接加大 yaw 增益；
- 相机倾斜、标签倾斜和 tag 平面不水平都会耦合到 `imageYaw`，当前只作为相对 yaw 保持，不作为绝对地理航向；
- 进入自旋后完全不使用 OpenMV 位置或姿态数据。

## 5. 构建与验证

```text
build/cyclone-v23-openmv-yaw-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
SHA-256: cddf590c4d6ec91820cc0ece70d6176e947e9d405c7d7374b3a217efd44fb0b8
```

- 28 个 C++ 主机测试通过；
- VisionHover yaw 捕获、正负方向、限幅、丢标签和打杆接管测试通过；
- NormalYawControl 视觉 yaw rate 请求和非法值测试通过；
- v23 profile / 预检离线校验通过；
- Teensy 4.0 编译通过。

尚未完成的实机验证：

- OpenMV `imageYaw` 的实际方向与符号；
- 相机安装旋转/偏心；
- 悬停中 yaw 保持的实际稳态误差；
- 视觉 yaw 与飞控 IMU 航向的长期一致性；
- 30/60 RPM 和未来 300 RPM。
