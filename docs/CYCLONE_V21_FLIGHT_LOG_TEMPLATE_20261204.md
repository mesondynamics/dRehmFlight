# Cyclone v21 实机试验记录模板

日期：2026-12-04（按实际日期修正）  
操作者：  
地点：  
机体/电池/电调版本：  
桨叶/大翼配置：□断桨台架　□5寸小桨普通悬停　□无大翼自旋　□其他：  

## 1. 固件与配置身份

- [ ] HEX：`build/cyclone-v21-transverse-lead-ab-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex`
- [ ] HEX SHA-256 与构建记录一致：`b44ec970915c1f922bbc8abbd0bc88e5708941cfb8e0550527ce75e59d43c37f`
- [ ] Hello build ID：`drehm-cyclone-rotor-v21-transverse-lead-ab-20261203`
- [ ] channels = 32
- [ ] state_count = 59（Hello 没有该字段时，从状态页核对）
- [ ] parameter_count = 114
- [ ] flight profile：`drehmflight-cyclone-rotor-v21`
- [ ] device profile：`drehmflight-cyclone-rotor-device-v21`
- [ ] Hello JSON 已保存：
- [ ] 完整 114 项 A0 参数已保存：
- [ ] `a0-parameters.json` 已保存为后续 reference：

## 2. 上机前安全检查

- [ ] 无裂纹、松动、异物和明显机构间隙
- [ ] 重心、电池、线束、激光模块位置确认
- [ ] GPIO14 只连接激光逻辑输入，不直接驱动激光功率
- [ ] 电机 M2/M4/M3 接线和旋向确认
- [ ] 当前桨叶/大翼配置与本次试验阶段一致，未把无大翼模型当作带翼高速批准
- [ ] IMU 方向与水平补偿确认
- [ ] SA cut 位置确认，低油门确认
- [ ] S1 中位约 1470–1530 µs
- [ ] 电源重启时 S1 不在自旋侧
- [ ] SA cut 时移动 S1 不产生电机输出
- [ ] 可立即断电/停止，人员和危险反射面清空

## 3. A0 参数闭锁

运行：

```sh
python3 tools/cyclone/validate_v21_preflight.py \
  a0-parameters.json --hello hello.json --trial A0 \
  --hex build/cyclone-v21-transverse-lead-ab-20261203/dRehmFlight_Teensy_BETA_1.3.ino.hex
```

必须为 `ok=true`，并确认：

- [ ] saved_revision = 0
- [ ] 参数 14 = 0（模型未宣称已标定）
- [ ] 参数 75 = 1（使用初始模型）
- [ ] 参数 82 = 90 °/s
- [ ] 参数 115 = 1.0
- [ ] 参数 118 = 1.0
- [ ] 参数 119 = 1.0
- [ ] 其余完整基线参数没有异常

## 4. 试验记录

每一行对应一次独立试验；任意一项中止条件出现，试验结果填“STOP”，不要用主观“感觉还行”替代。

| 编号 | 配置 | 方向 | 目标 | 实际稳定段 | 是否保护 | 是否正常制动/归并 | 结果 | 原始 RMPLOG |
|---|---|---:|---:|---:|---|---|---|---|
| N0 | 普通模式 | — | 短时悬停 |  |  |  |  |  |
| A0+ | A0 | 正向 | 15 RPM |  |  |  |  |  |
| A0− | A0 | 反向 | 15 RPM |  |  |  |  |  |
| B1+ | B1 | 正向 | 15 RPM |  |  |  |  |  |
| B1− | B1 | 反向 | 15 RPM |  |  |  |  |  |
| B2+ | B2 | 正向 | 15 RPM |  |  |  |  |  |
| B2− | B2 | 反向 | 15 RPM |  |  |  |  |  |
| C1+ | C1 | 正向 | 15 RPM |  |  |  |  |  |
| C1− | C1 | 反向 | 15 RPM |  |  |  |  |  |
| C2+ | C2 | 正向 | 15 RPM |  |  |  |  |  |
| C2− | C2 | 反向 | 15 RPM |  |  |  |  |  |
| A0+30 | A0 | 正向 | 30 RPM |  |  |  |  |  |
| A0−30 | A0 | 反向 | 30 RPM |  |  |  |  |  |
| A0+60 | A0 | 正向 | 60 RPM 诊断上限 |  |  |  |  |  |
| A0−60 | A0 | 反向 | 60 RPM 诊断上限 |  |  |  |  |  |

## 5. 每次试验必须保存

- 原始 RMPLOG；
- Hello/session/build ID；
- 写入前后的完整参数读回；
- 当前试验名、方向、目标转速；
- mode、保护原因、Roll/Pitch、目标/实测/滤波航向率；
- 三路 DShot、舵机、`attitudeScale`、`liftScale`；
- 主循环周期、工作耗时、IMU/DShot 健康状态；
- 中止原因或正常退出说明。

## 6. 立即停止条件

- [ ] Roll/Pitch 或机臂上下摆动连续增大
- [ ] `attitudeScale` 或 `liftScale` 持续低于 0.95
- [ ] 保护原因位出现
- [ ] 航向率明显跟不上或正反向明显不对称
- [ ] 舵机接近极限
- [ ] 单路电机命令反复接近零
- [ ] IMU、DShot、主循环、遥测异常
- [ ] 无法确认自旋受控减速或完成归并

## 7. 结论

普通模式：  
低速双向：  
30 RPM 双向：  
60 RPM 诊断：  
是否允许下一阶段：  
需要回退到的配置：  
需要复核的原始记录：  

> 60 RPM 无大翼阶段只能作为受保护诊断上限；一次成功不能证明高速功能完成，也不能替代重复双向验证和后续带翼重新建模。
