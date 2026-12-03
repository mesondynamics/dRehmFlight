# 三旋翼 OpenMV N6 视觉悬停接入（v22 候选）

日期：2026-12-03  
固件身份：`drehm-cyclone-rotor-v22-openmv-hover-20261203`  
硬件：Teensy 4.0、CRSF（Serial5）、DShot300、MPU6050、OpenMV N6

> v23 曾试验 tag-relative yaw 控制；按最新要求，v24 起只把 OpenMV `imageYaw` 放到遥测工作台，不加入运动控制。v25 将 CH7/SG 改为三档模式开关并取消 CH7/CH8 配平；v26 让中档与下档同为普通自稳，并在视觉锁定时用摇杆调整目标位姿。详见 [v24 yaw monitor](CYCLONE_V24_OPENMV_YAW_MONITOR_20261203.md)、[v25 SG vision lock](CYCLONE_V25_SG_VISION_LOCK_20261203.md) 与 [v26 stick target](CYCLONE_V26_STICK_TARGET_20261203.md)。

## 1. 串口结论

**OpenMV N6 不接 USB `Serial`、Serial5、Serial3，也不使用 Serial2。**

| 功能 | Teensy 串口/引脚 | 处理 |
|---|---|---|
| RemoteMCU 地面站 | USB `Serial` | 保持不变，不能接 OpenMV |
| CRSF 遥控器 | `Serial5`：RX21/TX20 | 保持不变，不能复用 |
| 旧 DSM 入口/激光相关 | `Serial3`：RX15/TX14 | 不复用；GPIO14 继续给激光同步输出 |
| **OpenMV N6** | **`Serial4`：RX16/TX17** | **新增专用视觉链路** |
| Serial2 | RX7/TX8 | 不使用；当前代码仍将 7/8 作为 servo2/servo3 输出脚 |

接线：

```text
OpenMV P14 / UART7 TX  -> Teensy pin 16 / Serial4 RX
OpenMV GND             -> Teensy GND
Teensy pin 17 / TX4    -> OpenMV P13 / UART7 RX   （可选，当前只接收）
```

双方均为 3.3 V TTL。OpenMV N6 不耐 5 V。生产波特率严格为 **460800 8N1**，无流控。

因此，**不需要改动 CRSF、USB、DShot300 或激光 GPIO14 的连接**；只需增加上述三根视觉链路线，并确认 Teensy pin16/17 没有外接其他硬件。

## 2. 接收协议

飞控新增 `OpenMVVision.h`，按 OpenMV 工程的 `PROTOCOL.md` 接收固定 68 字节二进制帧：

- `AA 55` 帧头、版本 1、类型 1；
- 小端字段；
- CRC-16/CCITT-FALSE，覆盖 0..63 字节；
- `5A A5` 帧尾；
- 支持断帧、粘帧、丢字节后的重新同步；
- 校验有限浮点、四元数范数、Tag ID、confidence、height；
- 统计 CRC 错误、坏帧、无效姿态、序号丢帧和最近有效帧时间；
- 每个 2 kHz 控制周期最多读取 48 字节，不等待串口，视觉链路不能阻塞姿态控制。

OpenMV 默认目标 Tag ID 为 0。无效心跳只表示相机在线，**不能用于控制**。视觉数据超过默认 120 ms 未更新时自动失效。

## 3. 按钮与状态机

> v25 起本节“按钮”语义已被 CH7/SG 三档电平开关取代：下档自稳、中档预留、上档视觉锁定。以下 v22 按钮描述只保留为历史实现记录，当前操作见 [v25 SG vision lock](CYCLONE_V25_SG_VISION_LOCK_20261203.md)。

CRSF 接收器现在解析 16 个通道；v22 的视觉悬停按钮约定为：

- **CRSF CH9**（原始通道索引 8）；
- `>=1700 µs` 视为按下；
- 上升沿触发一次；释放不会立即退出；再次上升沿取消当前视觉悬停；
- CH5 SA、CH6 S1、CH1 油门、CH2/CH3 大幅横向输入仍具有更高安全优先级。

状态：

```text
Disabled -> Arming -> Active
                         | 视觉丢失 -> Lost
                         | 人工接管/再次按键 -> Cancelled
```

进入 `Active` 必须同时满足：

1. 已解锁；
2. 当前是普通模式，CH6 没有自旋请求；
3. CH5 未切断；
4. 飞控和 IMU 正常；
5. Tag ID、confidence、tilt、height 和 CRC 均有效；
6. 有效视觉帧连续稳定达到 dwell 时间；
7. 捕获瞬间油门被锁存为悬停基准。

视觉失效、进入自旋、SA cut、飞控故障或明显人工横滚/俯仰输入会立即清零视觉修正，不盲目保持旧位置。

## 4. 控制边界

视觉层只叠加在 `FlightMode::Normal` 的普通模式输入上：

- `x` 误差产生 Roll 修正；
- `y` 误差产生 Pitch 修正；
- `height H` 误差产生小范围油门修正；
- IMU 姿态环仍是快速姿态稳定主回路；
- OpenMV 四元数和 tilt 首阶段用于有效性和记录，不直接替代 IMU 快环；
- 一旦进入 Spin/Braking/Aligning，视觉位置与姿态不参与电机、舵机或自旋控制。

当前默认坐标映射按相机图像“上方为机体前方”实现：

```text
+视觉 x（图像右） -> +Roll（机体右移）
+视觉 y（图像下） -> -Pitch（机体后移）
+高度不足          -> +Throttle
```

首次上电必须先用低风险、低油门、人工接管条件验证两个横向方向；如果相机绕光轴安装方向不同，不能直接启用视觉控制，必须先修正映射或重新定义相机外参。

## 5. v22 可调参数

参数默认保持关闭，视觉参数写入后仍需要通过 CH9 触发：

| ID | 名称 | 默认 |
|---:|---|---:|
| 120 | `vision_hover_enable` | 0 |
| 121 | `vision_min_confidence` | 0.10 |
| 122 | `vision_valid_dwell_s` | 0.30 |
| 123 | `vision_max_age_ms` | 120 |
| 124 | `vision_roll_gain_1_m` | 4.0 |
| 125 | `vision_pitch_gain_1_m` | 4.0 |
| 126 | `vision_height_gain_1_m` | 1.5 |
| 127 | `vision_max_xy_correction` | 0.20 |
| 128 | `vision_max_height_correction` | 0.12 |
| 129 | `vision_max_tilt_deg` | 15 |
| 130 | `vision_max_position_error_m` | 0.35 |
| 131 | `vision_command_slew_1_s` | 1.5 |

第一轮不应追求“完全不动”，先确认：方向正确、按钮状态正确、丢帧退出正确、视觉退出后不影响自旋。

## 6. 记录字段

RemoteMCU 仍保持 32 个波形通道、59 个状态卡。v22 将波形通道 28–31 改为：

- 28：OpenMV 标签 X（m）；
- 29：OpenMV 标签 Y（m）；
- 30：OpenMV 垂直高度 H（m）；
- 31：OpenMV confidence（0–1）。

状态 58 的低字节仍是原有 SpinStatus，高字节为视觉悬停状态：

```text
0 Disabled, 1 Arming, 2 Active, 3 Lost, 4 Cancelled
```

这样可以直接把视觉误差、视觉状态和电机/姿态/加速度/舵机数据放在同一份悬停记录里。

## 7. 实机操作顺序

### A. 断桨通电

1. 暂不写入参数 120=1；
2. 检查 P14→16、GND、460800；
3. 确认 RemoteMCU 可读到 v22 build 和 126 个参数；
4. 确认 CRSF CH9 能在 1000/2000 µs 间变化；
5. 观察 OpenMV 有效帧、序号、confidence、X/Y/H；
6. 拔掉 OpenMV 或遮挡标签，确认视觉状态进入 Lost/Disabled；
7. 拨动 CH6 进入自旋请求，确认视觉状态退出且视觉字段不改变自旋输出。

### B. 低风险普通模式

1. 标签平放，确认相机视野覆盖标签；
2. 飞手手动起飞，保持普通模式；
3. 暂时只启用数据接收和记录；
4. 验证 CH9 上升沿进入 Arming，稳定帧后进入 Active；
5. 验证轻微位置偏移时修正方向正确；
6. 视觉丢失或人工横向输入时立即恢复人工控制；
7. 先采集记录，再讨论增益和高度修正，不在首次飞行中写参数。

### C. 参数生效后的重复悬停

落地、SA cut、油门最低、完整读回 126 个参数后，才允许逐项修改 121–131。每次只改一组参数，并保存独立记录。

### D. 自旋分级

视觉悬停完成后，先退出视觉控制，再按现有保护流程做 15 RPM、30 RPM、60 RPM。进入 Spin 后不使用 OpenMV 的位置/姿态数据。

**300 RPM（1800 deg/s）不属于当前固件的验证范围，不能按 v22 直接上机。**

## 8. 上机前自动预检

将 RemoteMCU 导出的完整参数读回保存为 `preflight-parameters.json`，将 hello 保存为 `hello.json`。预检必须在工作区根目录执行：

```text
python3 tools/cyclone/validate_v22_preflight.py \
  preflight-parameters.json \
  --hello hello.json \
  --hex build/cyclone-v22-openmv-hover-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```

预检会 fail-closed 检查：

- v22 build ID、126 个参数、32 个波形通道、59 个状态卡；
- 参数 ID 1–119 与新增 ID 120–131 的完整读回、类型、边界和基线值；
- `vision_hover_enable` 默认必须为 0；只有断桨/低风险流程完成后，使用 `--vision-enabled` 单独复核 ID 120=1；
- 本地固件的 Serial4 RX16/TX17、460800 8N1、CRSF CH9、OpenMV 68 字节帧和 v22 Web profile 一致性；
- 可选 HEX 的 SHA-256 必须为 v22 已编译文件的摘要。

启用试验时：

```text
python3 tools/cyclone/validate_v22_preflight.py \
  preflight-parameters.json \
  --hello hello.json \
  --reference preflight-baseline.json \
  --vision-enabled \
  --hex build/cyclone-v22-openmv-hover-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```

第二条命令只允许 ID 120 相对基线变为 1，其他参数必须完全一致。预检通过不等于已经完成实机验证；它只证明“当前固件、串口/按钮连接约定和参数读回”没有在上机前发生配置错配。
