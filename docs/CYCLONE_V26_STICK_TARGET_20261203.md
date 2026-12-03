# v26：CH7/SG 视觉锁定与摇杆目标位姿调整

日期：2026-12-03  
固件：`drehm-cyclone-rotor-v26-stick-target-20261203`  
基线：v25 的 CH7/SG 三档模式与 CH7/CH8 配平移除

## 1. CH7/SG 三档

| 档位 | 原始值 | 行为 |
|---|---:|---|
| 下 | 约 1000 µs | 普通三旋翼自稳/手动模式 |
| 中 | 约 1500 µs | 与下档相同，普通自稳/手动；预留 |
| 上 | 约 2000 µs | 二维码视觉锁定 |

实现阈值：

```text
<= 1250 us  -> 模式 0（下档，普通自稳）
1250..1750 -> 模式 1（中档，普通自稳/预留）
>= 1750 us  -> 模式 2（上档，视觉锁定）
```

状态 43 显示 `0/1/2`。CH7 是电平开关：中/下档立即退出视觉锁定并清空视觉目标。

自旋模式仍由现有 **CH6/S1** 选择，不因为 CH7 档位改变。已确认原始 **CH1 是 yaw**，不用于自旋选择。

## 2. 视觉锁定与摇杆目标调整

CH7 上档且视觉有效时：

1. 等待有效帧和 dwell；
2. 捕获当前 tag-relative `X/Y/height` 作为目标；
3. 锁定后，摇杆不再直接叠加姿态/油门指令，而是移动目标位姿；
4. CH7 中/下档立即退出，恢复普通自稳和直接摇杆控制。

### 摇杆映射

```text
Roll 右          -> 目标 OpenMV X 增大（机体向右）
Pitch 前         -> 目标 OpenMV Y 减小（机体向前）
Throttle 高于基准 -> 目标高度增大
```

默认调整速率和范围：

```text
targetAdjustDeadband      = 0.05
targetAdjustXYMps         = 0.20 m/s（满杆）
targetAdjustHeightMps     = 0.12 m/s（满杆）
maxTargetOffsetM          = 1.00 m
maxTargetHeightOffsetM    = 0.80 m
```

目标被限制在捕获点附近的上述范围内。视觉位置误差超过 0.35 m 时仍会退出锁定，防止目标移动后飞机跟不上。

锁定期间视觉环负责 Roll/Pitch/Collective；yaw 仍由飞控原有航向控制处理，OpenMV `imageYaw` 继续只显示、不参与控制。

## 3. 新增普通模式诊断

状态 52/53 仍是 confidence/tilt。v26 在普通模式额外把状态 54/55 复用为目标 X/Y：

| 状态 | 普通模式 | 自旋模式 |
|---:|---|---|
| 43 | CH7 模式 0/1/2 | 同左 |
| 44 | 视觉锁定目标高度 m | 同左 |
| 52 | OpenMV confidence | 原自旋含义 |
| 53 | OpenMV tilt | 原自旋含义 |
| 54 | 视觉锁定目标 X m | 航向率误差超限时间 |
| 55 | 视觉锁定目标 Y m | 推力方向误差超限时间 |

波形 28/29/30/31 仍是当前 OpenMV X/Y/H/imageYaw，不是目标值。

## 4. 构建

```text
build/cyclone-v26-stick-target-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
SHA-256: d5eabcba7390f930e3506bafb2fa0b344cd766f0e8922d58bd3467ad4d8cbf8c
```

## 5. 台架验收

2026-12-03 已烧录 v26。ID 120 现在由 `applyNormalHoverAtStartup` 在每次启动时固化设为 1；断电重启后不需要再通过 RemoteMCU 开启。

```text
build: drehm-cyclone-rotor-v26-stick-target-20261203
recording boot_id: 4038783315
power-cycle boot_id: 2266688258
latest flight boot_id: 2266688258
parameters/channels/states: 126 / 32 / 59
ID 120 vision_hover_enable: 1（断电重启后读回仍为 1）
```

录制 `v26-ch7-target-verify-20261203`（13,691 帧，0 丢帧）记录到：

```text
151.118 s  CH7 上档，state 43 = 2，已解锁
152.119 s  Active，state 44 = 0.5375 m，state 54 = -0.0888 m，state 55 = -0.0151 m
160.128 s  CH7 回中，state 43 = 1，state 44/54/55 归零
```

说明捕获、锁定和中档退出均按预期工作。下档与中档走同一 `!switchHigh` 退出分支，本段没有单独物理拨下；该路径由主机单测覆盖。该段摇杆没有超出死区，因此“摇杆移动目标”只在本机单测覆盖，尚未在实机记录中产生目标变化。

建议后续复测：

1. 断桨，SA 停机，CH7 中/下档，确认状态 43 为 `1/0`；
2. CH7 上档，确认状态 43 为 `2`，进入 Arming/Active；
3. 状态 44/54/55 应出现捕获的目标高度/X/Y；
4. 小幅 Roll/Pitch/Throttle，确认目标 X/Y/H 改变、当前 X/Y/H 跟随；
5. CH7 回中/下档，确认状态 43 变化、视觉修正清零、状态 44/54/55 归零；
6. 视觉丢失、SA cut、CH6 自旋选择、飞控故障均应退出视觉层。

## 6. 2026-12-03 实飞问题与修正

录制 `v26-vision-lock-flight-20261203`（229 s，23,637 帧，0 丢帧）显示：

```text
627.1 s   CH7 上档
627.57 s  进入 Active，目标 H=0.682 m, X=0.103 m, Y=-0.031 m
628.58 s  进入 Lost；之后 CH7 一直保持上档，未自动重新锁定
655.6 s   CH7 回中，退出视觉层
```

现象是视觉锁定后飞机来回摆动并离开 tag 区域；手动搬回 tag 下方后，因为状态机已锁存在 Lost，未重新捕获目标，所以松手后仍会漂走。

根因有两点：

1. 相机随体安装，飞机俯仰/横滚时 tag 在图像中的位置会变化，但 v26 之前直接把原始 `OpenMV x/y` 当作水平位移误差，形成姿态—位置正反馈。
2. 单帧无效心跳会把视觉状态锁到 Lost；旧逻辑必须重新拨 CH7 才能再次捕获。

修正：

- `VisionHover` 新增 `leveledPose()`：用当前 Roll/Pitch 和 OpenMV `z` 把原始相机向量投影到水平航向系，再计算目标误差。
- `OpenMVVisionReceiver` 增加 `lastValid_/controlPose()`：短时无效心跳最多保持最近有效位姿 `maxAge`，不再因为单帧丢失立即失效。
- `VisionHover` 的 Lost 状态在重新获得稳定有效位姿后自动回到 Arming 并重新捕获目标；Cancelled 仍要求显式拨 CH7 退出。
- 普通模式状态 54/55 仍显示目标 X/Y，但现在是水平投影后的目标。

新构建：

```text
build/cyclone-v26-stick-target-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
SHA-256: d5eabcba7390f930e3506bafb2fa0b344cd766f0e8922d58bd3467ad4d8cbf8c
boot after flash: 1346111439
ID 120: 1（启动固化）
```

修正后的飞行验证仍需进行，重点观察：锁定后是否还会持续漂移、Lost 后 tag 重新出现是否能自动恢复、以及摇杆目标调整是否正常。

## 7. 仍待确认

- 相机绕光轴安装、tag 平面不平、倾斜耦合尚未补偿。
- 视觉锁定尚未实机飞行验证；ID 120 已由启动固化保持为 1，CH7 中/下档不会进入视觉层。
