# 速度估计修复规格（P0，根因修复）

> 背景：2026-11-20 实测 SP=0 静置时 `vehicleSpeed` 上报 ±20~29 count/50ms，而位置差分只有 0.1~8mm/s
> （≈0.05~4.3 count/50ms）——**估计值比真实速度大 1~2 个数量级**。速度环（K=-0.10、N=0.8）因此长期
> 在 ±0.8° 两端切换（bang-bang），表现为"小摆 → 突然大摆 → 漂移"。修参数无意义，必须先修估计。

> ⚠️ **2026-11-23 极性更正**：本文中"speedKp 必须为负 / `K=-0.10` 稳定"的结论**已否证**。
> 实测 `K=-0.10` 是正反馈（静置 20s 摆 139mm、Δ→46.7° 触发保护）；`K=+0.10` 才稳（摆 7.2~8.0mm、漂移 +0.01mm/s）。
> 现默认 `K=+0.10`；接口 `SP>0=后退` 由内部取反（`speedCmd = -value`）保证，`speedLoopDirection` 保持 -1。


## 1. 根因（代码级）

`control/speed_est.cpp` 的双层 Kalman：
- 400Hz `predictVehicleSpeedKalman()`：`vehicleSpeed += a_fwd * trust * IMU_ACCEL_TO_SPEED_GAIN * dt`，
  单周期限幅 `MAX_IMU_SPEED_DELTA_PER_CYCLE=0.02` ⇒ **每秒最多可注入 8 count/50ms 的假速度**；
- 100Hz `correctVehicleSpeedKalman()`：`K = P/(P+R)`，P 有下限 `0.02`、R=0.20/0.08
  ⇒ 低速时修正时间常数约 1s，**压不住 IMU 偏置/振动积分**；
- 结果：静止时 `vehicleSpeed` 被 IMU 积分主导，编码器修正太弱。

## 1b. 更正（2026-11-23，执行者数量级核对后）：本 SPEC 的"IMU 根因"很可能不成立

按代码逐行核算：
- 400Hz 预测实际单拍增量 = `a(≤0.6g) × trust × 3.0 × 0.0025 = ≤0.0045` count/50ms，
  即**每秒最多注入 ≈1.8 count/50ms**；`MAX_IMU_SPEED_DELTA_PER_CYCLE=0.02` 需要 `a≥2.67g` 才触发，实际永不触发。
- 100Hz 修正 `K=P/(P+R)`，P 平衡点≈0.1、R=0.20 → K≈0.33 → 每秒衰减 ≈98%。
- ⇒ IMU 路径最坏稳态假速度 ≈ **1.8 count/50ms**，**不可能解释实测的 ±20~29**。

因此 ±20~29 只可能来自：① `rawVehicleSpeed`（编码器差分抖动/真实轮子摆动）；② **轮子真的在来回摆**。
对照 2026-11-20 的 20s 轨迹（位置跨距 78.7mm、单帧最大 −14.9mm ⇒ 瞬时 ≈60mm/s），**②（真实摆动）可能性最大**。

**判定方法（烧录后 20s 静置）**：看 D 帧第 18 列 `rawVehicleSpeed` 的中位数：
- 若 <2 → 假速度确实来自估计层，本修复应达标；
- 若也 ±20+ → 是真实摆动/编码器，需改用**控制侧**修法（静止时削弱速度环权限，或改用低增益位置保持），
  本 SPEC 的四项仍保留（它们压 IMU 慢漂与静止追噪声，是必要条件）。

## 2. 修法（三层，全部在估计层，不碰控制结构）

### 2.1 位置差分速度 `posDiffSpeed`（新增，作为低速真值）
`tick100()` 里每 100ms 用位置差分算一次，并一阶低通：
```c
// 100ms 窗口位置差分 → count/50ms：Δcount / 0.1s * 0.05
float v = (vehiclePosition - posDiffRef) / 0.1f * 0.05f;
posDiffRef = vehiclePosition;
posDiffSpeed = 0.5f * posDiffSpeed + 0.5f * v;   // 100ms 一次，即 5Hz 更新
```
（`vehiclePosition` 单位 = 平均编码器 count，10.8 count/mm；此差分天然平均掉量化噪声。）

### 2.2 一致性钳制（核心）
每 100ms 比较估计值与位置差分；连续不一致就**强制拉回**：
```c
float tol = fmaxf(3.0f, 0.6f * fabsf(posDiffSpeed) + 2.0f);   // count/50ms
if (fabsf(vehicleSpeed - posDiffSpeed) > tol) {
    if (++speedMismatchCount >= 5) {          // 5×100ms = 0.5s
        vehicleSpeed = posDiffSpeed;          // 强制对齐
        speedKalmanP = 1.0f;                  // 重置协方差，重新信任测量
        speedMismatchCount = 0;
    }
} else {
    speedMismatchCount = 0;
}
```

### 2.3 低速时关闭 IMU 积分预测
`predictVehicleSpeedKalman()` 里：
```c
// 低速段（|位置差分速度| < 3 count/50ms ≈ 5.5mm/s）不信任 IMU 积分，
// 否则加速度偏置/振动会被积成假速度。
imuSpeedPredictionTrust = (fabsf(posDiffSpeed) >= IMU_TRUST_MIN_POS_SPEED) ? 1.0f : 0.0f;
```
（保留原 trust 变量语义；高速段仍为 1.0。）

### 2.4 速度环死区（配套，`control/cascade.cpp`）
P 之前对误差做死区，避免静止时追噪声：
```c
if (fabsf(speedError) < SPEED_ERROR_DEADBAND) speedError = 0.0f;   // J=2.0
```
放在 `speedPContribution = speedKp * speedError;` 之前；积分门控原本就用 J，保持不变。

## 3. 新增常量（`core/cfg.h`，不进参数表、不动 FORMAT_VERSION）
```c
const float POS_DIFF_WINDOW_S        = 0.1f;   // 位置差分窗口
const float SPEED_MISMATCH_TOL_BASE  = 3.0f;   // count/50ms
const uint8_t SPEED_MISMATCH_CONFIRM = 5;      // 连续 5 次（0.5s）
const float IMU_TRUST_MIN_POS_SPEED  = 3.0f;   // count/50ms
```

## 4. 验收

1. `pio run` 通过，记录 Flash/RAM（当前 90020B / 8360B）；
2. **静态判据（最关键）**：`SP=0` 静置 20s，逐帧比较 `vehicleSpeed` 与位置差分：
   - `|vehicleSpeed|` 中位数 < **2 count/50ms**；
   - 目标角落在 `O±N` 两端的样本占比 < **5%**（现在几乎 100%）；
   - 位置漂移 |drift| < 2mm/s。
3. **动态判据**：`SP=8`（max-travel 40、fall-deg 5）能给出方向正确、量级合理的位移，
   稳态速度与位置差分一致（不再是 ±N 端点切换）。
4. `X=0` 旧路径与 v2 路径**都**受益（估计层修复与控制结构无关）。

## 5. 禁止
- 不改控制结构（位置斜坡/前馈/速度 PI 的算式不动）；
- 不改直立 PD / 姿态 Kalman；
- 不动 `panel/`、D/G 帧格式、22 项参数表、`FORMAT_VERSION`。
