# 运动控制 v2 规格（照抄四个可运行步进平衡车工程的共同结构）

> 分支：`feature/motion-v2`（从 `refactor/lean-split` 分出，基线 Flash 89440B / RAM 8356B）
> 依据：`docs/research/STEPPER-CODE-STUDY.md`（Wangshucai / kamilpinas / kairobyte / lgitrt）
> 目标：把"速度误差 × P → 直接改倾角"换成"**速度指令 → 位置斜坡 → 位置环 → 速度环 PI → 倾角**"，
> 并加**输出最小速度**抗静摩擦。

---

## 1. 新数据流（100Hz 外环，`control::outerLoop()`）

```
SP (count/50ms)
   │  斜坡：每 10ms 前进一步
   ▼
targetPos (count)      targetPos += SP * 0.2      // 0.2 = 10ms/50ms
   │
   ▼
位置环  posErr = clamp(targetPos - vehiclePosition, ±POS_ERR_CLAMP)
        velCmd = clamp(X * posErr, ±Y)            // X=positionKp, Y=MAX_POSITION_RETURN_SPEED
   │
   ▼
速度环  speedError = velCmd - vehicleSpeed
        P = K * speedError
        I = I_gain * ∫speedError dt   （条件积分 + 抗饱和）
        D = E * d(speedError)/dt      （默认 0）
        leanCmd = dir * (P + I + D)   →  clamp ±N
   │
   ▼
直立 PD（400Hz，不变）

输出级（新）：mixMotors 之后、setMotor 之前
        if (cmd != 0 && |cmd| < MIN_HZ) cmd = sign(cmd)*MIN_HZ
```

## 2. 与旧行为的开关（必须是运行时可切，便于 A/B）

```c
// cascade.cpp
if (positionKp > 0.0001f) {
    // 新路径：位置斜坡 + 位置环 + 速度 PI
} else {
    // 旧路径：velCmd = speedCmd（保持 2026-11-20 之前的行为，用于回退对比）
}
```
因此 **`X=0` 即完整回退旧行为**，不需要改代码/重烧。

## 3. 参数（沿用现有 22 项，不新增，不改 FORMAT_VERSION）

| 键 | 变量 | 旧默认 | 新默认 | 理由 |
|---|---|---:|---:|---|
| `X` | positionKp | 0.0 | **0.02** | 已有"实测安全值"，位置误差 1 count → 0.02 count/50ms |
| `Y` | MAX_POSITION_RETURN_SPEED | 0.30 | **2.0** | 0.30 count/50ms ≈ 0.55mm/s 太小；4 倍速度余量 |
| `M` | POSITION_DEADBAND_COUNT | 12.0 | **2.0** | 12 count ≈ 1.1mm 会让起步迟钝 |
| `K` | speedKp | -0.10 | **+0.10**（2026-11-23 极性修正） | 内部速度指令/测量统一"向前=正"，dir=-1 下 **K 必须为正**才负反馈；幅值 0.10 → 饱和点 N/|K|=8 count/50ms |
| `I` | speedKi | 0.0 | **0**（若启用必须与 K 同号=正） | 2026-11-23：正确极性下 I 必须为 **+**；量级≈K/τ（τ=1~3s → +0.03~+0.10） |
| `N` | MAX_SPEED_ANGLE | 0.80 | **2.00** | 恢复成"安全限幅"而非工作限幅（配合 K 缩小） |
| `MS` | MAX_TARGET_FORWARD_SPEED | 30 | 30 | 不变 |

> **⚠️ 2026-11-23 极性更正（实车实测，覆盖本 SPEC 旧结论）**
> 旧默认 `K=-0.10` 与 `speedLoopDirection=-1` 叠加 = 双重取负 = **正反馈**（静置 20s：摆 139mm / 漂移 +7.69mm/s / Δ 46.7° 触发保护）。
> 正确极性是 **K>0**（实测 **+0.10 最优**：摆 7.2~8.0mm、漂移 +0.01mm/s；+0.20 摆 7.6mm；+0.05 摆 32.7mm）。
> 为保持接口 `SP>0=后退` 不变，`SP` 写入时取反（内部 `speedCmd` 正=前进），`speedLoopDirection` 保持 **-1** 不动。
> 本 SPEC 下文凡出现负 K（如 `K=-0.03`）的数值/结论均以本节为准。

新增两个编译期常量（放 `core/cfg.h`，不进参数表，避免动 FORMAT_VERSION）：
```c
const float MOTION_RAMP_DT_RATIO = 0.2f;    // 10ms/50ms
const float POS_ERR_CLAMP        = 60.0f;   // count，≈5.5mm，防位置环被大误差拖飞
const float MIN_HZ               = 60.0f;   // 输出最小 STEP 频率（抗静摩擦），待实测
const float MIN_HZ_START         = 0.0f;    // 分档：可从 0 起逐级调
```

## 4. 必须保持的东西

1. `^` 手动通路优先级不变（`motionWasBusy` 时清 SP、跳过速度环）；
2. `updateAuthority()` 里 `targetBalanceAngle = O + authority*(normalAuthority*speedAngleCorrection + leanOffset)` 不变；
3. 倒地/IMU 失效/掉拍三条保护路径不变，且都要**把新的积分与位置参考清零**；
4. `SP=0` 时斜坡停止推进、位置环把目标锁在当前处（`targetPos = vehiclePosition`，不产生回位拉扯）——避免"停车后自己往回走"；
5. D/G 帧格式不变（位置/速度字段填现有值）。

## 5. 验收

1. `pio run` 成功，记录 Flash/RAM（允许小幅变化）；
2. `X=0` 时行为与基线一致（可用 token/公式对照说明）；
3. 代码审查：位置斜坡只在 100Hz 外环推进一次；积分在饱和/停车/保护时清零；
4. 上机（需用户在场）：`SP 8/16/30` 三级，`--max-travel 40`、`--fall-deg 5`，每级看稳态速度是否非零且可重复；
5. 若失控：`X=0` 后退回旧行为，或 `git checkout` 回 `refactor/lean-split`。

## 5b. 修订（2026-11-20，执行中确认）：位置环必须带速度前馈

**问题**：§1 写的是纯 P 位置环 `velCmd = X*posErr`。要维持巡航 v 必须有稳态 `posErr = v/X`：
`X=0.02`、v=`SP=8` → 需要 `posErr=400 count`，但 `POS_ERR_CLAMP=60` 把它限死 ⇒ `velCmd` 最大只有
`0.02×60=1.2 count/50ms ≈ 2.2mm/s`，SP=8/16/30 会全部饱和到同一速度。

**修法（采纳，依据 lgitrt 的 PID 版与 kamilpinas 的位置斜坡）**：位置环只修残差，前馈给指令速度本身。

```c
float trim  = clampf(positionKp * posErr, -Y, Y);              // 修正量限幅：Y=2.0 保持
float velCmd = speedCmd + trim;                                 // 前馈 = 指令速度，不经过 Y
velCmd = clampf(velCmd, -MAX_TARGET_FORWARD_SPEED, MAX_TARGET_FORWARD_SPEED);  // 总限幅 = MS
```

**要点**：`Y` 是"修偏能力"上限（2.0 count/50ms ≈ 3.7mm/s），不是巡航速度上限；巡航速度上限由 `MS` 管。
`X=0` 分支下 `trim` 恒为 0，退化为旧路径 `velCmd = speedCmd`。

## 6. 禁止

- 不改直立 PD / 姿态 Kalman / 速度 Kalman 的算法（只允许在 OUTER 层加位置斜坡与 I）；
- 不动 22 项参数表的顺序与 `FORMAT_VERSION`；
- 不烧录（Lead 负责），不连 BLE。
