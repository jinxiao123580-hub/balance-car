# 运动控制 v2 实现报告（task-10）

- 分支：`feature/motion-v2`（基线 `30ff50e`，Flash 89440B / RAM 8356B）
- 规格：`docs/refactor/SPEC-motion-v2.md`；依据 `docs/research/STEPPER-CODE-STUDY.md`
- 构建：`pio run` **SUCCESS**，**Flash 89956B（+516）/ RAM 8360B（+4）**
  - +4B RAM = 新全局 `rampTargetCount`（1 个 float）
  - +516B Flash = 位置斜坡/位置环/前馈分支 + X=0 旧路径分支 + MIN_HZ/清故障代码

---

## 1. 改动清单（逐文件）

### 1.1 `core/cfg.h`（+3 常量，不进参数表）
```c
const float MOTION_RAMP_DT_RATIO = 0.2f;   // 位置斜坡：10ms/50ms
const float POS_ERR_CLAMP        = 60.0f;  // 位置误差钳位 [count]（≈5.5mm）
const float MIN_HZ               = 60.0f;  // 输出最小 STEP 频率 [Hz]（抗静摩擦）
```

### 1.2 `core/state.h`
- 新增 `extern float rampTargetCount;`（位置斜坡目标 [count]）+ 单位/读写说明；
- 更新 `speedKp/speedKi/MAX_SPEED_ANGLE/positionKp/Y/M/speedError` 的默认值与职责注释（v2）。

### 1.3 `control/cascade.h`
- 新增 `bool positionLoopActive();`、`void clearMotionIntegrator();`
- 更新 `outerLoop()` 文档为 v2 数据流 + X=0 旧路径。

### 1.4 `control/cascade.cpp`（核心）

**(a) 参数默认值（22 项表、FORMAT_VERSION 均未动）**

| 变量 | 旧 | 新 |
|---|---:|---:|
| `speedKp`（K） | -0.10 | **-0.03** |
| `speedKi`（I） | 0.0 | **0.30**（正号 = SPEC 值；代码内 I 项取负，见 §4） |
| `MAX_SPEED_ANGLE`（N） | 0.8 | **2.0** |
| `positionKp`（X） | 0.02 | 0.02（v2 总开关，X>0.0001 生效） |
| `MAX_POSITION_RETURN_SPEED`（Y） | 0.30 | **2.0** |
| `POSITION_DEADBAND_COUNT`（M） | 12.0 | **2.0** |
| `MAX_TARGET_FORWARD_SPEED`（MS） | 30 | 30（不变） |

**(b) 新增全局**：`float rampTargetCount = 0.0f;`

**(c) 运行时开关**
```c
bool positionLoopActive() { return positionKp > 0.0001f; }   // X>0.0001 → v2；X=0 → 旧路径
```

**(d) `outerLoop()` 重构（100Hz）**
```c
if (motionWasBusy) speedCmd = 0.0f;          // 与 ^ 手动通路互斥（保持原逻辑）

float velCmd = 0.0f;
if (positionLoopActive()) {                  // ===== 运动控制 v2 =====
  if (speedCmd != 0.0f) rampTargetCount += speedCmd * MOTION_RAMP_DT_RATIO;  // ① 位置斜坡
  else { rampTargetCount = vehiclePosition; speedIntegral = 0.0f; }          // SP=0：锁当前 + 清积分
  float posErr = rampTargetCount - vehiclePosition;                          // ② 位置环
  posErr = clampf(posErr, -POS_ERR_CLAMP, POS_ERR_CLAMP);
  if (posErr > POSITION_DEADBAND_COUNT) posErr -= POSITION_DEADBAND_COUNT;   //    死区 M（连续扣除）
  else if (posErr < -POSITION_DEADBAND_COUNT) posErr += POSITION_DEADBAND_COUNT;
  else posErr = 0.0f;
  float trim = clampf(positionKp * posErr, -MAX_POSITION_RETURN_SPEED, MAX_POSITION_RETURN_SPEED); // ③ 只修残差
  velCmd = speedCmd + trim;                                                  // ④ 前馈 = 指令速度
  velCmd = clampf(velCmd, -MAX_TARGET_FORWARD_SPEED, MAX_TARGET_FORWARD_SPEED); // ⑤ MS 总钳
  positionSpeedTarget = velCmd; targetForwardSpeed = velCmd;                 // 遥测/兼容读者
} else {                                     // ===== X=0 旧路径（2026-11-20 之前）=====
  if (speedCmd != 0.0f) targetForwardSpeed = speedCmd;
  if (jogPositionControl) positionSpeedTarget = targetForwardSpeed;
  if (targetForwardSpeed > MAX_TARGET_FORWARD_SPEED) targetForwardSpeed = MAX_TARGET_FORWARD_SPEED;
  if (targetForwardSpeed < -MAX_TARGET_FORWARD_SPEED) targetForwardSpeed = -MAX_TARGET_FORWARD_SPEED;
  velCmd = targetForwardSpeed;
}
speedError = velCmd - vehicleSpeed;          // 速度环输入
...
const bool holdStill = positionLoopActive() && speedCmd == 0.0f;   // SP=0：每拍清积分
if (holdStill || jogAngleControl || manualPitchBusy || fabsf(speedKi) < 1e-6) speedIntegral = 0.0f;
else if (outerLoopAuthority >= 0.2f && fabsf(speedError) > SPEED_ERROR_DEADBAND) { ...原条件积分+抗饱和... }
speedAngleUnclamped = speedLoopDirection * (P + I + D) + jogLeanOffset;  // 原式不变
... N 限幅 + slew（原式不变）
```

**(e) `clearMotionIntegrator()`**
```c
void clearMotionIntegrator() { speedIntegral = 0.0f; rampTargetCount = vehiclePosition; }
```

### 1.5 `control/motor.cpp`（输出最小速度，补丁 A）
```c
void mixMotors(float turnOffsetHz) {
  float motor1Command = finalBalanceOutput + turnOffsetHz;
  float motor2Command = finalBalanceOutput - turnOffsetHz;
  if (positionLoopActive()) {                 // X=0 时整段跳过 → 旧路径逐表达式一致
    if (motor1Command != 0.0f && fabsf(motor1Command) < MIN_HZ) motor1Command = (motor1Command > 0 ? MIN_HZ : -MIN_HZ);
    if (motor2Command != 0.0f && fabsf(motor2Command) < MIN_HZ) motor2Command = (motor2Command > 0 ? MIN_HZ : -MIN_HZ);
  }
  setMotor1(motor1Command); setMotor2(motor2Command);
}
```

### 1.6 `control/balance.cpp`（三条保护路径共用清故障）
`clearOutputDiagnostics()` 末尾追加 `clearMotionIntegrator();`。
main 的掉拍 / IMU 失效 / 倒地三条路径都调用 `clearControlOutputDiagnostics()` → 必然经过这里。

### 1.7 `remote/position_jog.cpp`（谁负责什么）
```c
// v2 激活时禁用 remote 驻车 hold（位置控制已上移到 control::outerLoop，两套位置环不能同时写 targetForwardSpeed）
bool positionHoldEnabled = (positionKp > 0.000001f) && !control::positionLoopActive();
```
X=0 时表达式等价于原 `positionKp > 1e-6` → 驻车 hold 行为恢复原样。

### 1.8 `main.cpp`（倒地路径的位置参考同步，1 行 + 注释）
倒地分支在 `vehiclePosition = 0.0f;` 之后补 `rampTargetCount = 0.0f;`
（`clearMotionIntegrator()` 在此之前把 ramp 锁到了"归零前"的 vehiclePosition，必须再同步）。

### 1.9 未动的部分
`panel/` 零改动（`git diff --stat software/firmware/src/panel/` 为空）、D/G 帧格式零改动、
22 项参数表顺序零改动、`FORMAT_VERSION` 仍为 **3**、直立 PD / 姿态 Kalman / 速度 Kalman 算法零改动。

---

## 2. 数据流

```
SP(k) [count/50ms]                                     ┌─ 100Hz(control::outerLoop) ─┐
  └─位置斜坡 rampTargetCount += SP*0.2                  │                            │
       └─posErr = clamp(ramp-pos, ±60)，再扣死区 M=2     │                            │
            └─trim = clamp(X*posErr, ±Y=2)              │  位置环只修残差            │
                 └─velCmd = clamp(SP + trim, ±MS=30)    │  前馈给巡航速度            │
                      └─speedError = velCmd - vehicleSpeed                          │
                           └─P=K*err, I=Ki*∫err(条件积分+抗饱和), D=Kd*d(err)/dt    │
                                └─dir*(P+I+D)+jogLean → clamp ±N=2° → slew 0.1°/拍   │
                                     └─ speedAngleCorrection                        │
└─────────────────────────────► updateAuthority(): targetBalanceAngle = O + authority*(normalAuthority*corr + leanOffset)
                                     └─ 直立 PD @400Hz（不变）→ finalBalanceOutput
                                          └─ mixMotors(): finalBalanceOutput ± turn，再过 MIN_HZ
```

单位：`1 count/50ms = 20 count/s = 1.85 mm/s`；`10.8 count = 1 mm`；斜坡 `SP=30 → 600 count/s ≈ 55.5mm/s`。

---

## 3. `X=0` 等价性说明

### 3.1 分支级（结构等价，可随时 `X 0` 运行时不重烧回退）
| 环节 | X=0 时行为 | 与基线 |
|---|---|---|
| 位置斜坡 | 不执行（`rampTargetCount` 只在 v2 分支读写） | 无此环节 → 等价 |
| 位置环 | 不执行；`trim/POS_ERR_CLAMP/M` 均不参与 | 无此环节 → 等价 |
| 速度目标 | `velCmd = targetForwardSpeed` | 基线同 |
| SP 覆盖 | `if (speedCmd != 0) targetForwardSpeed = speedCmd` | 基线 `if/else if` 结构等价（`motionWasBusy` 分支里 speedCmd 先清 0，结果相同） |
| 目标速度限幅 | `±MAX_TARGET_FORWARD_SPEED` 两行逐字保留 | 等价 |
| `speedError` | `velCmd - vehicleSpeed`（velCmd=targetForwardSpeed） | 等价 |
| P/I/D 合成 / N 限幅 / slew | 逐字保留 | 等价 |
| 条件积分 | `holdStill=false`，其余条件逐字保留 | 等价 |
| MIN_HZ | `positionLoopActive()=false` → 整段跳过 | 等价 |
| remote 驻车 hold | `!positionLoopActive()=true` → 恢复原 `positionKp>1e-6` 判据 | 等价 |

代码级核对（`verify_motion_v2.py`）：
- X=0 分支包含基线 4 条关键语句（SP 覆盖 / jog 行列 / 上下限幅）逐字一致；
- X=0 分支代码中 **`trim`、`POS_ERR_CLAMP`、`MIN_HZ`、`rampTargetCount`、`POSITION_DEADBAND_COUNT` 均不出现**（脚本输出全 False）。

### 3.2 数值级（要"和基线一模一样"还需 3 条参数）
`X=0` 只回退**结构**；参数默认值已按 SPEC 改过，因此若要和 2026-11-20 之前的实车行为逐数值一致，再执行 3 条 RAM 命令（或 `LOAD` 旧闪存记录）：
```
K -0.10     I 0     N 0.8
X 0
```
此时速度环每个表达式与基线相同（除已按 SPEC 删除的死代码路径）。

---

## 4. ⚠️ 实现中发现的 SPEC 符号问题（已按"参数正号 + 代码内取负"处理，请复核）

SPEC §3 写 `I=0.30`，但本代码里 P/I/D 三项**先相加、再统一乘 `speedLoopDirection(-1)`**：
```c
speedAngleUnclamped = speedLoopDirection * (speedPContribution + speedIContribution + speedDContribution) + jogLeanOffset;
```
而 `speedKp=-0.03`（负号是实车确认的正确方向）。若按字面写 `speedIContribution = speedKi*speedIntegral`（I 正号参与相加），
积分项与 P 项**反向**：误差为正时 P 想往前推、I 想往后拉 → 极限环/发散。

host 仿真（100Hz 全链路 + 一阶车体模型）验证：
| 实现 | SP=8 | SP=16 | SP=30 |
|---|---|---|---|
| `I=+0.30` 正号直接相加 | 发散（−135mm/s 反向饱和） | 发散（−133mm/s） | 发散（−136mm/s） |
| `I` 与 `K` 同向（本实现） | 15.4mm/s 收敛 | 27.4mm/s 收敛 | 50.1mm/s 收敛 |

**最终实现（两全）**：
- 参数/面板保持 **`I = +0.30`**（SPEC 值，用户按 SPEC 输入 `I 0.30` 就是对的，PAR 回显也是 0.30）；
- 代码内 I 项取负以与 P 同向：`speedIContribution = -speedKi * speedIntegral`；
  抗饱和里两处 `candidateUnclamped/currentUnclamped` 同步用 `- speedKi * ...`（三处一致，已核对）。
- 注释里写清"负号原因"，避免后来者又改回正号。

（等价替代：把默认值改成 `I=-0.30`、公式保持 `speedKi*∫err`；但那样用户在面板按 SPEC 输入 0.30 会炸，故不采用。）

## 5. 保护路径核对

| 路径 | 触发点 | 清积分 | 清位置参考 |
|---|---|---|---|
| 掉拍 | `controlGapUs >= 2×CONTROL_PERIOD_US` → `clearControlOutputDiagnostics()` | ✅ `clearMotionIntegrator()` | ✅ `rampTargetCount = vehiclePosition` |
| IMU 失效 | 连续 8 拍读失败 → `clearControlOutputDiagnostics()` | ✅ | ✅ |
| 倒地 | `confirmedFall || emergencyFall` → `clearControlOutputDiagnostics()` + 位置归零 | ✅ | ✅ 先锁 vehiclePosition，随后 `vehiclePosition=0` 处再同步 `rampTargetCount=0` |
| ^ 运动接管 | `remote::motionDriveTick` → `clearSpeedLoopForMotionBypass()` | ✅（原有） | 不适用（运动环接管期间不跑 outerLoop） |
| SP=0 | `outerLoop` v2 分支 + `holdStill` | ✅ 每拍清 | ✅ 锁到当前 `vehiclePosition`（无回位拉扯） |

---

## 6. 上机测试建议（需用户在场；Lead 负责烧录）

烧录前准备：车架空/手扶、急停断电可及；手机 BLE 保持连接（参数在线改，不用重烧）。

**第 0 步：静止基线（X=0）**
1. 上电，`?` 确认参数回显：`X=0?`（若闪存有旧记录先 `X 0`）；`K=-0.10 I=0 N=0.8`（如要对照基线）。
2. 静置 10s：确认 `SP=0` 时 pitch 稳定、电机不叫（这是 MIN_HZ 关闭状态）。
3. 记录 `?` 与 G/D 帧基线。

**第 1 步：v2 首次上电（原地，不落地）**
1. `X 0.02`（恢复 v2；其余默认已生效：`Y=2 M=2 K=-0.03 I=0.30 N=2`）。
2. 架空测试 `SP 8`：观察 D 帧第 7 列（speedAngleCorrection）是否稳定在 +0.05~0.2°、第 11 列（positionSpeedTarget）≈8、电机方向正确（向前）。
3. **重点风险**：MIN_HZ=60Hz 常开，静止时可能看到 ±60Hz 抖动/爬行 → 见 §7 风险 1。若抖动明显，先把 `MIN_HZ` 降为 30（改 `core/cfg.h` 重编）或加 `speedCmd != 0` 门控（一行）。

**第 2 步：落地低速（X=0.02，KION 默认）**
按 Lead 的验收参数：`--max-travel 40`、`--fall-deg 5`（或人工把关）
| 级 | 命令 | 预期（仿真参考） | 观察点 |
|---|---|---|---|
| L1 | `SP 8` | ≈15mm/s 稳态，位移可重复 | 起步不点头、稳态速度非零；0→8→0 往返后位置漂移 ≤ 数 mm |
| L2 | `SP 16` | ≈27mm/s | 过冲峰值约 35mm/s，看是否触发 fall-deg 5 |
| L3 | `SP 30` | ≈50mm/s | 过冲峰值约 72mm/s（行程内！max-travel 40 用于限制） |
每级之间 `SP 0` 停 3s，确认"停车不自己往回走"（ramp 锁当前）。

**第 3 步：参数复核**
`?` 确认 `I` 显示 **0.30**（正号）、`K=-0.03`、`N=2`、`Y=2`、`M=2`、`X=0.02`。

**第 4 步：回退通道**
任意时刻 `X 0` → 立即回旧路径（不用重烧）；若仍失控：断电，或 `git checkout refactor/lean-split -- software/firmware/src` 重烧基线。

**仿真参考（host, 100Hz 全链路 + 一阶车体模型 G=40 count/50ms per deg、τ=0.3s）**
| SP | 稳态 v (count/50ms) | ≈mm/s | 峰值 mm/s |
|---:|---:|---:|---:|
| 8 | 8.30 | 15.4 | 16.4 |
| 16 | 14.82 | 27.4 | 34.6 |
| 30 | 27.06 | 50.1 | 72.1 |
（实测会因真实摩擦/增益不同而偏低；此表只用于判断"量级/方向/过冲"是否正确。）

---

## 7. 已知风险与建议（未自行改动，等 Lead 决定）

1. **MIN_HZ 常开**：`X>0` 时电机命令只要非零就抬到 ±60Hz。静摩擦明显时会改善低速连续性，但**静止/停车后可能与直立环形成 ±60Hz 抖动/缓慢爬行**（研究笔记也提示"从 30Hz 起试"）。
   一行缓解方案（若实测有漂移）：`if (positionLoopActive() && (speedCmd != 0.0f || fabsf(vehicleSpeed) > 2.0f))` 再加 MIN_HZ。
2. **位置环抗积分饱和**：`POS_ERR_CLAMP` 只钳误差，`rampTargetCount` 本身无钳位；若车被按住不动一段时间，斜坡目标会跑到很远（但 trim 被 Y=2 钳住、停车时 SP=0 会锁回当前，所以不会累积成危险指令）。可选两行加固：`rampTargetCount = clampf(rampTargetCount, vehiclePosition - POS_ERR_CLAMP, vehiclePosition + POS_ERR_CLAMP);`（=真·位置参考抗饱和），是否加由你定。
3. **Y=2.0 的语义**：现在是"位置环修正量限幅"（≈3.7mm/s 修偏能力），不是总速度限幅（总限幅用 MS=30）。
4. `panel/cmd.cpp` 里 `X/Y/M/K/I/N` 行尾的旧默认值注释（如"Y 默认0.30"）已过时，但按红线**未动 panel/**；PAR 回显读的是运行时值，不会误导操作，只是源码注释旧。

---

## 8. 复现 / 证据
- 构建：`& "$env:USERPROFILE\.platformio\penv\Scripts\pio.exe" run -d "...\software\firmware"`
- 校验脚本（只读）：`C:\Users\10905\.dsh-analysis\refactor-pinghengche\verify_motion_v2.py`、`sim_motion_v2.py`
- 改动文件：`core/cfg.h`、`core/state.h`、`control/cascade.{h,cpp}`、`control/motor.cpp`、`control/balance.cpp`、`remote/position_jog.cpp`、`main.cpp`（1 行）
