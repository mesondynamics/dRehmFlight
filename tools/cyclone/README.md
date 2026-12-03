# Cyclone 开发工具

v10 为 2026-11-19 撞击后的台架核验版本。解锁与电机输出发生变化时，飞控保留事件的原始微秒时间、接收机 SA／油门读数、解锁状态、驱动故障、引脚异常位与 M2／M3／M4 的飞控端命令。RemoteMCU 网页的设备日志和原始 RMPLOG 都能查看 `motor seq=` 事件。32 路波形、59 项状态和 112 项参数沿用 v9。维修依据和验收步骤见[本轮故障复核](../../docs/CYCLONE_HOVER_INCIDENT_20261119.md)。

2026-11-19 静态标定版 `drehm-cyclone-rotor-v8-imu-20261119` 已烧录并停机复核。它沿用 v7 的应用配置及遥测布局，新增标定数据和独立复核结果见 [IMU 静态标定](../../docs/CYCLONE_IMU_CALIBRATION_20261119.md)。

随后试飞使用 v9 `drehm-cyclone-rotor-v9-pitch-trim-20261119`。参数 117 为普通模式 Pitch 回中配平，范围 ±2°，默认 0°，负值后仰。它作用于普通模式的目标姿态，并随 Pitch 杆打向端点逐步退出。更新时沿用限幅和推力轴限速，进入自旋时撤掉该配平。v9 仍为 32 路波形、59 项状态，应用参数增至 112 项。

本轮以 −0.5° 做一次对照。基准飞行中三杆处于死区，两段动力窗口的 Pitch 均值约 −0.18°、−0.09°，操作者观察到沿机头前飘。逐样本用电机命令、舵机 PWM 和现有共用倾角表估算后，模型未预测持续向前的合推力。真实三路推力轴可能因装配而各自偏离竖直，现有日志缺少独立的轴向测量及水平速度／位置。下一次机构标定应分别量三路在联动零位及悬停舵机范围内的前后、左右轴倾角，再更新各路推力轴模型。

上一轮实飞使用v7 `drehm-cyclone-rotor-v7-stop-20261105`，111项参数回读一致。15 RPM回退增益后完成一轮接近60 RPM的实机记录，用户反馈整体可用但有轻微晃动。模型、预设与部署记录见[完整动力学模型](../../docs/CYCLONE_ROTOR_MODEL.md)和[v7停转资格记录](../../docs/CYCLONE_V7_STOP_QUALIFICATION_20261105.md)。应用／设备采用v7 ID，32波形／59状态／111参数／8窗口。转速波形8／9／10／17在Web乘1/6显示RPM，原始RMPLOG仍为°/s。`inspect_recording.py`支持v3至v8的对应布局，状态含义以记录的Profile为准。

此前v5方向激光版已完成30°/s（5 RPM）单方向自旋，用户反馈旋转与激光正常，见[v4／v5实测](../../docs/CYCLONE_V4_SPIN_AND_V5_LASER_20261105.md)。该轮32波形／59状态／109参数使用旧v3 ID应用revision2；它的实飞与周期结果不能当作v7硬件验收。v7停转预设 `docs/remote-mcu/cyclone-v7-stop-test-parameters.json` 保留稳定PI 1.5／0.4；60 RPM单项预设 `docs/remote-mcu/cyclone-v7-60rpm-test-parameters.json` 只将参数82设为360°/s，必须在落地、SA停机时使用。60 RPM实机记录已归档，不能将一次记录当作参数辨识完成。

历史水平标定版加入独立找平后的IMU安装角补偿，用户反馈普通模式前飘“现在好很多了”，尚非位置闭环验收。首次低速自旋曾触发超速制动和制动超时，原始诊断保留于[首次自旋记录](../../docs/CYCLONE_SPIN_DIAGNOSTIC_20261105.md)及[水平标定记录](../../docs/CYCLONE_LEVEL_ALIGNMENT_20261105.md)，不代表当前v5状态。动力学与接线以[模型文档](../../docs/CYCLONE_ROTOR_MODEL.md)为准。激光使能后，普通模式解锁时常亮，自旋／制动／归并时仅在广义前方窗口有时限点亮，停机熄灭；状态36包含对齐切入事件，不能当圈数。v5试验预设为 `docs/remote-mcu/cyclone-v5-test-parameters.json`，每次重启后仅停机恢复并回读；分析工具不会下载固件、解锁、电机试转或自动写飞行参数。

2026-11-04下载、Yaw核对、动力地面检查、一次断电恢复和普通模式起飞记录见[硬件会话记录](../../docs/CYCLONE_HARDWARE_SESSION_20261104.md)。普通激光常亮和停机熄灭已有观察；用户确认会话修复版可离地，但沿机体+X前飘。最后一次12.8s电机命令段不等于已知空中时长，整段Yaw最大持向偏差约24.9°；先复核机械水平／机构零位，不据此盲调PID，自旋继续关闭。细节见[前飘复核](../../docs/CYCLONE_NORMAL_HOVER_20261104.md)。原v2软件快照、激光版硬件证据和会话修复版软件／硬件证据分别保留。

## RemoteMCU 应用配置

根据飞控报告的版本选用配置。v14 的滑杆每轴 ±2°，v15 至 v17 每轴 ±5°。这三版共用同一对 v15 应用／设备配置。首个波形窗显示 CH7 LS、CH8 RS 的 100 Hz 输入（µs），状态 43、44 约每秒显示一次普通模式的滑杆附加角（°，X 向前、Y 向左为正）。v15 至 v17 的 CH7 在 1787 µs 达到 +5°。附加角已计入右杆两轴操纵幅度的衰减，在指令方向限速之前取值，单列于固定俯仰配平之外。停机及自旋期间读数为零。v13 至 v19 的加速度、世界向上比力与三路实际电机命令使用相同通道。带配平滑杆的版本仅使用全程两滑杆均回中（1480–1520 µs）且附加角为零的记录窗拟合局部竖直推力。

v18 固件 `drehm-cyclone-rotor-v18-s1-direct-20261119` 使用独立面板。状态 11 显示实际模式，状态 59 显示 S1 直接选择状态（3 为普通可直切）。首个波形窗对照双向 60 RPM 目标与实测转速，随后可核对 CH6 脉宽。v19 固件 `drehm-cyclone-rotor-v19-spin-ramp-laser-20261119` 复用 v18 面板及相同通道。加速阶段的速率跟踪保护和退出低速后的激光指示见模型第 7.5、9 节。状态 35 是实际输出命令电平，状态 36 只计相位脉冲触发，计数时排除常亮。v18、v19 的稳定窗口筛选继续使用 µs 单位的波形 26 和 27。

v20 开发版配置 `drehmflight-cyclone-rotor-v20` 在 v18/v19 面板基础上增加参数 118 `spin_transverse_gyro_scale`，专用于自旋横向陀螺补偿 A/B。当前待刷写的 v21 固件身份为 `drehm-cyclone-rotor-v21-transverse-lead-ab-20261203`，配置 `drehmflight-cyclone-rotor-v21` 在此基础上增加参数 119 `spin_feedback_lead_scale`，把姿态反馈横向相位提前量单独拿出来做 A/B。v20/v21 都不是历史 v18/v19 记录的兼容替代；导入前必须确认飞控已烧录完全匹配的 build 和参数总数。参数预设见 `docs/remote-mcu/cyclone-v21-transverse-lead-ab-parameters.json`，明天的实机步骤见[自旋实机操作流程](../../docs/CYCLONE_SPIN_FLIGHT_PROCEDURE_20261203.md)。

单独运行可离线验证所选版本的布局、参数和引用关系。传入固件版本即可，例如 `--version v17` 会校验 v15 的现有面板，省略版本时沿用 v12 配置。v16/v17 的冷启动核对步骤、普通悬停预设和 v17 的 15 RPM 试验参数见[模型第 8 节](../../docs/CYCLONE_ROTOR_MODEL.md)。

```sh
python3 tools/cyclone/profile.py --version v21
```

Agent启动后导入应用和设备配置，并从目录回读核验；保持原选择，适用于飞控仍为旧固件时提前准备：

```sh
python3 tools/cyclone/profile.py --version v21 --install
```

新固件下载、build确认后，再在Web选用新应用，或显式选择：

```sh
python3 tools/cyclone/profile.py --version v21 --install --select
```

默认Agent为 `http://127.0.0.1:47301`，可通过 `--agent` 指定其他本机端口。工具只允许回环HTTP地址，只调用 `/api/profiles` 和 `/api/profiles/select`；不访问ESP32或MCU。重复执行不会为相同内容增加revision；修改使用Agent当前revision，冲突即停止。Agent生成的revision不一定等于仓库初始revision。

v21 自旋记录中，波形通道 26/27 在普通模式仍显示 CH7/CH8 配平（µs）；进入自旋、制动或归并后改为记录相位提前前的横向反馈目标 X/Y（N·m），Profile 显示为“µs / N·m”并保留 3 位小数。这样 `spin_transverse_work.py` 可以把参数 118 的陀螺路径和参数 119 的反馈路径分开重建；旧 v19/v20 记录没有这两个内部目标，只能做陀螺路径分析。

硬件就绪后，保存 RemoteMCU Hello 和完整参数读回 JSON，可在不接触硬件的情况下先做闭锁核验：

```sh
python3 tools/cyclone/validate_v21_preflight.py \
  preflight-parameters.json --hello hello.json --trial A0 \
  --hex build/cyclone-v21-transverse-lead-ab-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
# 后续 B/C/D 试验：与 A0 的完整 114 项基线逐项对照，只允许本试验 ID 变化
python3 tools/cyclone/validate_v21_preflight.py \
  trial-b1-parameters.json --hello hello.json \
  --reference a0-parameters.json --trial B1 \
  --hex build/cyclone-v21-transverse-lead-ab-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```

该工具只读本地文件，严格检查 v21 build、32 波形、114 项参数、schema/value 类型、范围、RAM-only 状态、完整安全基线和当前 A/B 试验值；提供 `--reference` 时还会逐项比较完整 A0 基线，只放行当前试验声明的参数变化；失败即停止，不进入解锁或自旋；提供 `--hex` 时还会阻止刷写产物与已验证 SHA-256 不一致的文件。

水平标定版应用布局为32通道、58状态、109参数、8窗口。新增参数113／114是机架真实水平时的原始 Roll/Pitch 示值，默认 +0.04°／−0.15°，仅停机可改；不是驾驶姿态配平指令。姿态及三轴角速度波形采用标定后的机体系，AccZ仍为传感器Z轴。若要重新读取原始水平示值，先在停机状态将113／114均设为0。

CSV列 ch01 对应通道ID0；通道31是自旋保护原因位，激光计数保留于状态36，不能套用v1布局。状态47–58和参数100–112用于监督器、停转判据与驾驶坐标交接。旧Yaw分析工具采用不同布局，不能读取本版记录；不能只依据schema1判断数据兼容。后续分析需要同一段的原始RMPLOG、CSV、录制metadata、Profile、前后参数快照和实际离地时间，不用模型预计力矩代替实测力矩。原始RMPLOG按网络接收顺序写入，须按boot隔离、按源序号排序去重并统计缺样，再推进执行器模型；不能在接收顺序中对晚到包直接积分。

本水平标定build的已结束记录可用 `inspect_recording.py RAW --metadata METADATA --boot BOOT [--start SECONDS --end SECONDS]` 作只读JSON核验。metadata接受Agent录制对象或stop响应；工具严格核对build和CRC，拒绝未结束或截断记录，输出源缺样、模式变化、通道统计及窗口末STATE。估计航向变化不是独立物理转角测量；缺样时不插值，不能用本工具的样本均值替代完整动态辨识。

用户已完成[120°往返航向核验](../../docs/CYCLONE_YAW_ANGLE_CHECK_20261105.md)，实际参考角明确为120°，不是90°；方向及角度量级相符，静置残余随时间变化，尚未写入比例或零偏修正。标定停机时飞行／自旋授权均已关闭，后续试飞前需重新检查和恢复所需授权。

## 构建离线模型文档

```sh
npm ci --prefix tools/cyclone --ignore-scripts
node tools/cyclone/build_model.cjs
```

也可把依赖安装在临时目录，将其 `node_modules` 路径作为第一个参数。默认源文件为 `docs/CYCLONE_ROTOR_MODEL.md`，产物为 `docs/reports/cyclone-rotor-model.html`；第二、第三参数可指定Markdown源文件与HTML目标，如本次60 RPM准备报告。构建时使用固定版本的Marked和MathJax，所有公式转成内嵌SVG，生成HTML无需网络、JavaScript或远程字体。

## 软件验证

```sh
python3 tools/run_host_tests.py --sanitize
arduino-cli compile \
  --fqbn teensy:avr:teensy40:usb=serial \
  --build-path /private/tmp/drehmflight-v21-compile \
  --output-dir /private/tmp/drehmflight-v21-output \
  Versions/dRehmFlight_Teensy_BETA_1.3
```

主机回归包含历史台架接口，`cyclone_spin_model_test.cpp` 对应本版统一物理链路，`cyclone_transition_safety_test.cpp` 检查低速制动、双向180°交接和保护边界。姿态仿真不包含平移、离地／落地接触、真实IMU振动或完整不确定性。硬件周期、实际激光相位和无吊绳飞行表现必须另外验证。

### v22 OpenMV 视觉悬停预检

v22 上机前使用独立的 126 参数 fail-closed 预检，不要复用 v21 的 114 参数预检：

```text
python3 tools/cyclone/validate_v22_preflight.py \
  preflight-parameters.json --hello hello.json \
  --hex build/cyclone-v22-openmv-hover-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```

默认检查 `vision_hover_enable=0`。断桨串口、CH9、视觉丢失和自旋旁路通过后，才使用 `--vision-enabled` 检查 ID 120=1；若提供 `--reference`，只有 ID 120 可以相对基线改变。

### v23 OpenMV yaw 预检

v23 仍为 126 参数、59 状态、32 通道，新增 tag-relative yaw 反馈；使用：

```text
python3 tools/cyclone/validate_v23_preflight.py \
  preflight-parameters.json --hello hello.json \
  --hex build/cyclone-v23-openmv-yaw-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```

v24 只显示 OpenMV yaw，不把 yaw 加入控制：

```text
python3 tools/cyclone/validate_v24_preflight.py \
  preflight-parameters.json --hello hello.json \
  --hex build/cyclone-v24-openmv-yaw-monitor-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```

波形 31 为原始 `imageYaw`（°）；普通模式状态 52/53 为 confidence/tilt，自旋模式恢复原义。

v25 将 CH7/SG 三档开关作为模式选择：下=自稳，中=预留，上=二维码视觉锁定。CH7/CH8 配平已取消；状态 43 显示模式 0/1/2，状态 44 显示视觉锁定目标高度。v26 进一步让中档与下档同为普通自稳，并在视觉锁定中用摇杆调整目标位姿；普通模式状态 54/55 显示目标 X/Y。v26 由 `applyNormalHoverAtStartup` 在每次启动固化 ID 120=1，断电重启后 CH7 上档视觉锁定仍可用。

```text
python3 tools/cyclone/validate_v25_preflight.py \
  preflight-parameters.json --hello hello.json \
  --hex build/cyclone-v25-sg-vision-lock-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```

v26 使用新的 126 参数、59 状态预设：

```text
python3 tools/cyclone/validate_v26_preflight.py \
  preflight-parameters.json --hello hello.json \
  --hex build/cyclone-v26-stick-target-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```
