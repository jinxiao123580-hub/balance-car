#include "control/attitude.h"

// ============================================================
// 全局状态定义（core/state.h 的 extern 在此落地，必须在全局作用域）
// ============================================================
// 姿态
// accPitch：加速度计解算倾角（已减 pitchZero）｜ 单位 deg ｜ 写：updateAttitude 400Hz ｜
//   读：updateKalman 当测量、遥测第28列、diag 窗口。
float accPitch = 0.0f;
// pitch：Kalman 融合倾角（控制主量，含毛刺抑制）｜ 单位 deg ｜ 写：updateAttitude 400Hz ｜
//   读：直立环/外环/倒地判据/手动通路/遥测 ｜ 400Hz。
float pitch = 0.0f;
// gyroPitchRate：俯仰角速度（已减零偏、已按 GY_DIRECTION 定向）｜ 单位 deg/s ｜
//   写：updateAttitude 400Hz ｜ 读：直立 D 项、updateKalman、遥测/diag ｜ 400Hz。
float gyroPitchRate = 0.0f;
// gyroTurnRate：转向角速度（gx-gyroXZero，乘 TURN_GYRO_DIRECTION）｜ 单位 deg/s ｜
//   写：updateAttitude 400Hz ｜ 读：remote::updateTurn 的 legacy PD、遥测 ｜ 400Hz。
float gyroTurnRate = 0.0f;
// gyroIntegAngle：陀螺输入角（去 kalmanBias 后 400Hz 积分的独立副本）｜ 单位 deg ｜
//   写：updateAttitude 每拍 +=(gyroPitchRate-kalmanBias)*dt ｜ 读：updateAttitude 算 innovation 分歧、遥测第30列 ｜ 400Hz。
float gyroIntegAngle = 0.0f;  // 真实KF输入角（去掉kalmanBias后的gyro积分），400Hz累计

// Kalman
// kalmanAngle：Kalman 内部角度状态（updateKalman 的直接返回值）｜ 单位 deg ｜ 写：updateKalman/calibrateIMU ｜
//   读：updateKalman 自身；控制使用毛刺抑制后的 pitch ｜ 400Hz。
float kalmanAngle = 0.0f;
// compAngle：互补滤波角度残留状态 ｜ 单位 deg ｜ 写：calibrateIMU 初始化 ｜ 读：无（互补滤波已删除，仅历史保留）。
//   2026-11-26 起复用为 lastTrustedAccPitch（加速度不可信拍的冻结输入，见下方 #define）：
//   理由是不新增 .bss、默认 env RAM 保持 8400B；开机初值与初始倾角一致，语义吻合。
float compAngle = 0.0f;  // 互补滤波角度状态(取代 kalmanAngle) → 现复用为 lastTrustedAccPitch
// （注：上一条“互补滤波角度状态(取代 kalmanAngle)”与当前实现不符：姿态融合实际使用 Kalman，
//   compAngle 只在 calibrateIMU 里赋初值；现仅有 updateAttitude 的 accPitch 冻结逻辑读写。）
// ===== Pitch 毛刺抑制 =====
// pitchPrev：上一拍有效 pitch（毛刺抑制基准）｜ 单位 deg ｜ 写/读：updateAttitude 毛刺判定 ｜ 400Hz。
float pitchPrev = 0.0f;  // 上一拍有效 pitch
// kalmanBias：Kalman 估计的陀螺零偏 ｜ 单位 deg/s ｜ 写：updateKalman 每拍 +=K1*innovation ｜
//   读：updateAttitude（积分角与分歧）、遥测第29列、diag 窗口 ｜ 400Hz。
float kalmanBias = 0.0f;
// P00..P11：Kalman 协方差矩阵 ｜ P00 单位 deg²、P01/P10 单位 deg·(deg/s)、P11 单位 (deg/s)² ｜
//   初值 [[1,0],[0,1]]（calibrateIMU 重置）｜ 写/读：updateKalman 的预测+修正 ｜ 400Hz。
float P00 = 1.0f;
// P01：角度-零偏协方差 ｜ 单位 deg·(deg/s) ｜ 初值 0 ｜ 写/读：updateKalman ｜ 400Hz。
float P01 = 0.0f;
// P10：零偏-角度协方差 ｜ 单位 (deg/s)·deg ｜ 初值 0 ｜ 写/读：updateKalman ｜ 400Hz。
float P10 = 0.0f;
// P11：零偏估计方差 ｜ 单位 (deg/s)² ｜ 初值 1.0 ｜ 写/读：updateKalman ｜ 400Hz。
float P11 = 1.0f;
// Q_angle：角度过程噪声 ｜ 单位 deg²/s ｜ 0.01 ｜ 写：无（常量）｜ 读：updateKalman 协方差预测 ｜ 400Hz。
float Q_angle = 0.01f;
// Q_bias：零偏过程噪声（随机游走）｜ 单位 (deg/s)²/s ｜ 原 0.03 → 0.003（1/10，见 cfg.h KALMAN_Q_BIAS）｜
//   写：无（常量）｜ 读：updateKalman ｜ 400Hz。依据见 cfg.h：0.03 会让 bias 随机游走过快，坏测量驱动跑飞。
float Q_bias = KALMAN_Q_BIAS;
// （注：旧描述与当前实现不符，以代码为准：姿态融合一直是 Kalman（updateKalman），互补滤波函数已按 SPEC §5 删除；
//   此标题为历史残留，其下的 accelMagnitude/accelMagnitudeError/dynamicR 服务于 Kalman 的动态测量噪声。）
// ===== 互补滤波(取代 Kalman 姿态融合) =====

// 加速度模长 / 动态测量噪声
// accelMagnitude：三轴加速度模长 ｜ 单位 g（静止≈1.0）｜ 写：updateAttitude ｜ 读：算 accelMagnitudeError ｜ 400Hz。
float accelMagnitude = 1.0f;
// accelMagnitudeError：||a|-1g|（**瞬时值**，不滤波）｜ 单位 g ｜ 写：updateAttitude ｜
//   读：accPitchIsTrustedNow 不可信闸门、IMU 预测可信度分档、遥测列 43 accelMagErrX1000 ｜ 400Hz。
//   注：dynamicR 插值与 learnBias 用的是低通后的 accelMagnitudeErrorFiltered（见下），本量保持瞬时，
//   诊断才能看到真实振动峰值。
float accelMagnitudeError = 0.0f;
// dynamicR：加速度计角度的动态测量噪声 ｜ 单位 deg² ｜ 0.02~1.20 线性插值｜ 写：updateAttitude 400Hz ｜
//   读：updateKalman 用 S=P00+dynamicR 算增益；遥测第41列。
float dynamicR = 0.03f;

namespace control {

// ============================================================
// 加速度可信度闸门（2026-11-26 姿态层修复，仅本文件使用，不进遥测/协议）
// ============================================================
// lastTrustedAccPitch：上一次"可信"的加速度角 ｜ 单位 deg ｜ 初值 0（calibrateIMU 后首拍可信时自动刷新）｜
//   写：updateAttitude 仅在可信拍用当前 accPitch 刷新 ｜
//   读：updateAttitude 在不可信拍把它当冻结输入传给 updateKalman（保持上次可信值）。
//   存储复用已废弃的 compAngle（互补滤波残留，calibrateIMU 只写不读）：不新增 .bss，
//   默认 env RAM 保持 8400B（见 compAngle 定义处说明）；开机初值即初始倾角，语义吻合。
#define lastTrustedAccPitch compAngle
// Norm gating only rejects invalid acceleration measurements. A real static
// tilt above 60 degrees is still a valid gravity direction, not a sensor glitch.
static inline bool accPitchIsTrustedNow() {
  return isfinite(accPitch) && isfinite(accelMagnitudeError) &&
         accelMagnitudeError <= ACC_ERR_UNTRUST;
}

// ============================================================
// 加速度模长误差判据的一阶低通（ACC_MAG_LPF_TAU_S，2026-11-29）
// 背景：轮子踏步的高频振动让瞬时 |||a||-1g| 中位 0.05~0.09、最大 0.56~1.04g（门限 0.10g），
//   errRatio 长期饱和 ⇒ dynamicR≈R_HIGH（加速度计几乎被丢）；同时 learnBias 被 ACC_ERR_LOW
//   长期关掉 ⇒ 只剩纯陀螺积分 + 未学习的零偏，有效平衡点漂。
// 处理：只对**判据输入** ||a|| 做一阶低通；errRatio(→dynamicR) 与 learnBias 用滤后值。
//   不可信闸门(accPitchIsTrustedNow)、imuSpeedPredictionTrust 分档、遥测列 43 仍用瞬时值。
// ============================================================
// s_accelMagFiltered：低通后的三轴加速度模长 ||a|| ｜ 单位 g ｜ 初值 1.0（静止）｜
//   写/读：updateAttitude 每 400Hz 拍。
static float s_accelMagFiltered = 1.0f;
// s_accelMagFilterInit：低通状态是否已用首个实测采样初始化（避免上电瞬态）｜ 写/读：updateAttitude。
static bool s_accelMagFilterInit = false;
// accelMagnitudeErrorFiltered：|s_accelMagFiltered-1g| ｜ 单位 g ｜ 写：updateAttitude 每拍 ｜
//   读：updateKalman（learnBias 使能）与 updateAttitude（errRatio→dynamicR）。
//   ACC_MAG_LPF_TAU_S<=0 时它逐拍等于瞬时 accelMagnitudeError（旧行为）。
static float accelMagnitudeErrorFiltered = 0.0f;

// ============================================================
// 加速度Pitch
// 竖装BMI270：X = 上下
// Z = 前后；Y = 俯仰转轴
// ============================================================
// calculateAccelPitch：atan2(-az,-ax) 求重力方向角 ｜ 无参 ｜ 返回 deg。
// 轴向：竖装 BMI270 → X≈上下、Z≈前后、Y=俯仰转轴；重力在 X-Z 平面的分量决定倾角。
// 调用：updateAttitude 每 400Hz 拍一次；calibrateIMU 采初始角时也调用 ｜ 边界：无除法、无 NaN（atan2(0,0)=0）。
float calculateAccelPitch() {
  return atan2f(- az, - ax) * 180.0f / PI;

}
// ============================================================
// Kalman
// ============================================================
// Two-state angle/bias Kalman. References: lgitrt estimate_pitch() for
// prediction on rejected measurements, innovation gating, adaptive R and Joseph
// update; PX4 AttitudeEstimatorQ for low-rate bias learning.
float updateKalman(float measuredAngle, float measuredRate, float dt) {
  if (!isfinite(measuredRate) || !isfinite(dt) || dt <= 0.0f) return kalmanAngle;
  kalmanAngle += dt * (measuredRate - kalmanBias);

  // Prediction always advances, including while accel is rejected.
  P00 += dt * (dt * P11 - P01 - P10 + Q_angle);
  P01 -= dt * P11;
  P10 -= dt * P11;
  P11 += Q_bias * dt;
  if (!accPitchIsTrustedNow() || !isfinite(measuredAngle)) return kalmanAngle;

  const float innovation = remainderf(measuredAngle - kalmanAngle, 360.0f);
  float measurementR = dynamicR;
  float variance = P00 + measurementR;
  if (!isfinite(variance) || variance <= 0.0f) return kalmanAngle;
  // Reject an inconsistent direction even when |a| remains near 1g (3 sigma).
  // There is no absolute innovation cutoff: after a measurement outage,
  // growing prediction uncertainty allows valid data to re-acquire the angle.
  if (innovation * innovation > 9.0f * variance) return kalmanAngle;

  float K0 = P00 / variance;
  // Limit a measurement correction by increasing R, preserving covariance
  // consistency instead of clipping the internal angle after the update.
  if (fabsf(K0 * innovation) > PITCH_GLITCH_DEG) {
    measurementR = fmaxf(measurementR,
                        P00 * (fabsf(innovation) / PITCH_GLITCH_DEG - 1.0f));
    variance = P00 + measurementR;
    K0 = P00 / variance;
  }
  // Bias is learned only from low-dynamic, small-residual measurements.
  // 模长判据用低通后的误差（ACC_MAG_LPF_TAU_S）：高频振动不再长期关掉零偏学习；
  // 真实线性加速度（DC）仍会被滤后值识别，保留原保护。
  const bool learnBias = accelMagnitudeErrorFiltered <= ACC_ERR_LOW &&
                         fabsf(measuredRate) < 10.0f && fabsf(innovation) <= 8.0f;
  const float K1 = learnBias ? P10 / variance : 0.0f;
  kalmanAngle += K0 * innovation;
  kalmanBias = clampf(kalmanBias + K1 * innovation,
                     -KALMAN_BIAS_CLAMP_DPS, KALMAN_BIAS_CLAMP_DPS);

  // Joseph update supports K1=0 without falsely reducing bias uncertainty.
  const float old00 = P00, old01 = P01, old10 = P10, old11 = P11;
  const float a = 1.0f - K0;
  P00 = a * a * old00 + K0 * K0 * measurementR;
  P01 = a * (old01 - K1 * old00) + K0 * K1 * measurementR;
  P10 = a * (old10 - K1 * old00) + K0 * K1 * measurementR;
  P11 = old11 - K1 * (old01 + old10) + K1 * K1 * (old00 + measurementR);
  P01 = P10 = 0.5f * (P01 + P10);
  return kalmanAngle;
}

// ============================================================
// 姿态更新
// ============================================================
// updateAttitude：400Hz 姿态链总入口（无参/无返回）。
// ① accPitch=加速度角-pitchZero；② gyroPitchRate=GY_DIRECTION*(gy-gyroYZero)；
// ③ 模长/误差（瞬时值 + ACC_MAG_LPF_TAU_S 一阶低通后的判据值）；
// ④ dynamicR：滤后 errRatio 与 innovRatio 取大者线性插值 R_LOW~R_HIGH；
// ④.5 模长异常拒绝测量；方向异常由 updateKalman 的创新门控筛选。
//    本拍改用 lastTrustedAccPitch 冻结输入（updateKalman 内跳过测量修正、不更新 bias）；
// ⑤ Kalman预测/修正；⑥ 控制侧输出步长限制，pitchPrev每拍跟进，不永久拒绝大差值；
// ⑦ gyroIntegAngle 积分（共用bias，并非独立真值）；⑧ imuForwardAccelG=dir*(az+sin(pitch))，限幅±0.60g 后低通；
// ⑨ 按 accelMagnitudeError 分档 imuSpeedPredictionTrust（1.0/0.45/0.12）；⑩ gyroTurnRate。
// 调用：control::tick400() 每 400Hz 拍一次 ｜ 边界：所有输出为有限值；毛刺抑制只动 pitch，不改 Kalman 内部状态。
void updateAttitude() {
  // --------------------------------------------------------
  // 1. 原始加速度角
  // --------------------------------------------------------
  // 加速度角：先解算再减固定安装偏置 pitchZero（不减开机姿态，见 cfg.h 注释）。
  accPitch = calculateAccelPitch() - pitchZero;
  // --------------------------------------------------------
  // 2. Pitch轴陀螺仪角速度
  // --------------------------------------------------------
  // 俯仰角速度：减开机零偏后乘方向系数（gy 已在 readBMI270 翻转过一次）。
  gyroPitchRate = GY_DIRECTION * (gy - gyroYZero);
  // --------------------------------------------------------
  // 3. 计算三轴加速度模长
  //
  // SparkFun BMI270库已将加速度换算为g。
  // 静止时理论上接近1g。
  // --------------------------------------------------------
  // 模长：SparkFun 库输出单位已是 g，静止≈1.0g。
  accelMagnitude = sqrtf(ax * ax + ay * ay + az * az);
  // 判据输入的一阶低通：s += α·(‖a‖-s)，α = dt/(τ+dt)，τ=ACC_MAG_LPF_TAU_S。
  // 首个采样用实测 ‖a‖ 初始化，避免上电瞬态（s 初值 1.0 但实际可能倾斜）把 errRatio 顶满。
  // τ<=0（ACC_MAG_LPF_TAU_S=0）时每拍直接 s=‖a‖：逐拍等价旧行为，用于 A/B 对照与回归判别力验证。
  if (ACC_MAG_LPF_TAU_S > 0.0f) {
    if (!s_accelMagFilterInit) {
      s_accelMagFiltered = accelMagnitude;
      s_accelMagFilterInit = true;
    } else {
      const float alpha = CONTROL_DT / (ACC_MAG_LPF_TAU_S + CONTROL_DT);
      s_accelMagFiltered += alpha * (accelMagnitude - s_accelMagFiltered);
    }
  } else {
    s_accelMagFiltered = accelMagnitude;
  }
  // 瞬时误差：遥测列 43 accelMagErrX1000、不可信闸门(ACC_ERR_UNTRUST)、预测可信度分档仍用它。
  accelMagnitudeError = fabsf(accelMagnitude - 1.0f);
  // 滤后误差：只喂 errRatio(→dynamicR) 与 learnBias（见 updateKalman）。
  accelMagnitudeErrorFiltered = fabsf(s_accelMagFiltered - 1.0f);
  // --------------------------------------------------------
  // 4. 根据 |a|-1g 动态调整R
  //
  // 越偏离1g，说明线性加速度/振动越明显，
  // 这时accPitch可信度降低。
  // --------------------------------------------------------
  // 连续插值：加速度模长误差 0 -> ACC_ERR_HIGH 平滑映射 R
  // 静止/低速：R小(0.02)，acc权重高，抑制陀螺零偏积分漂移
  // 高速/振动：R大(1.20)，acc权重低，防止线性加速度污染角度
  // 双判据：(1) 加速度模长误差（振动/线性加速度）(2) 方向分歧 innovation（毛刺）
  // 真实运动：accPitch 与 gyroInt 同步变化 → innovRatio 小 → 不影响
  // accPitch 单拍毛刺：gyroInt 不动 → innovRatio 大 → dynamicR 拉满 → 降低加速度权重
  // errRatio：滤后 |‖a‖-1g| 归一化到 [0,1]（ACC_ERR_HIGH=0.10g 对应 1.0）——振动/线性加速度判据。
  // 2026-11-29：改用 ACC_MAG_LPF_TAU_S 一阶低通后的 accelMagnitudeErrorFiltered（见本函数 §3），
  //   高频振动不再误触发"丢弃加速度计"；真实线性加速度（DC）滤后不变，仍触发。
  float errRatio = accelMagnitudeErrorFiltered / ACC_ERR_HIGH;
  if (errRatio > 1.0f) {
    errRatio = 1.0f;
  }
  // innovRatio：单拍预测残差归一化到 [0,1]（ACC_INNOV_HIGH=20° 对应 1.0）——单拍毛刺/方向异常判据。
  // 2026-11-27 修正：原实现用 |accPitch - gyroIntegAngle|，但 gyroIntegAngle 是"不被加速度校正的
  //   长期陀螺积分"（见下方 ⑦），会随残余零偏无限漂移。实测 293 s 录制里
  //   |gyroIntegAngle - pitch| 中位 27.3°、71.7% 采样 >20° ⇒ innovRatio 长期饱和 1.0
  //   ⇒ dynamicR 恒为 R_HIGH(1.20)（实测 84.8% 采样 ≥1.15）⇒ 加速度计几乎不被信任，
  //   角度只能跟陀螺积分走，这正是"车已歪十几度而融合角仍贴着 O"的机制之一。
  //   改为**单拍预测残差**：只比较"本拍加速度角"与"上一拍融合角 + 陀螺单步预测"，
  //   长时间漂移不会累积进该判据；语义仍是原来的"单拍毛刺"，不需要新增状态。
  const float predictedAccPitch = pitchPrev + gyroPitchRate * CONTROL_DT;
  float innovRatio = fabsf(accPitch - predictedAccPitch) / ACC_INNOV_HIGH;
  if (innovRatio > 1.0f) {
    innovRatio = 1.0f;
  }
  // 取两判据的较大者，插值出 dynamicR：静止 0.02（信 acc）、振动/毛刺 1.20（信陀螺）。
  float combinedRatio = (errRatio > innovRatio) ? errRatio: innovRatio;
  dynamicR = R_LOW_DYNAMIC + (R_HIGH_DYNAMIC - R_LOW_DYNAMIC) * combinedRatio;
  // --------------------------------------------------------
  // 4.5 加速度可信度闸门：不可信拍冻结 accPitch 输入
  // --------------------------------------------------------
  // 模长异常先拒绝；正常模长的方向异常仍需通过创新门控。
  // 理由：2026-11-26 实测 accel 完全不可信（|a|-1g 峰值 1.6g、accPitch ±91°）。旧逻辑只按
  //   dynamicR 削权后仍把坏值喂进 Kalman，经 P10/innovation 把 kalmanBias 喂到 -13.2~+11.3°/s，
  //   真实转动被 bias 吸收 → 车实际歪十几度而 pitch≈0。
  // 处理：可信 → 用当前 accPitch 并刷新 lastTrustedAccPitch；不可信 → 用上一次可信值（保持），
  //   且 updateKalman 内跳过本拍测量修正、冻结 bias（否则冻结值回灌仍会把 pitch 钉在冻结值上）。
  const bool accPitchTrustedNow = accPitchIsTrustedNow();
  if (accPitchTrustedNow) {
    lastTrustedAccPitch = accPitch;
  }
  const float measuredAccPitch = accPitchTrustedNow ? accPitch : lastTrustedAccPitch;
  // --------------------------------------------------------
  // 5. Kalman融合
  // --------------------------------------------------------
  // Kalman 融合（dt=CONTROL_DT=2.5ms）；返回的是无毛刺抑制的 kalmanAngle。
  // 不可信拍跳过测量修正，但角度和协方差预测继续进行。
  pitch = updateKalman(measuredAccPitch, gyroPitchRate, CONTROL_DT);
  // Bound the control-facing step, but always advance the reference. The old
  // rejection left pitchPrev unchanged forever after a persistent >5 deg gap.
  pitch = pitchPrev + clampf(pitch - pitchPrev, -PITCH_GLITCH_DEG, PITCH_GLITCH_DEG);
  pitchPrev = pitch;
  // 真实KF输入角 = gyroPitchRate 去掉 kalmanBias 后在 400Hz 积分。
  // 只发这个积分角，电脑端不再做 5Hz 快照积分，根治面板紫线漂移。
  // 真实 KF 输入角的独立积分：只发这个角给上位机，避免 5Hz 快照积分造成的紫线漂移。
  // 单位：deg；每拍 + (gyroPitchRate-kalmanBias)*2.5ms。
  gyroIntegAngle += (gyroPitchRate - kalmanBias) * CONTROL_DT;
  // --------------------------------------------------------
  // 6. 根据Pitch去除Z轴重力分量，得到前向线加速度趋势
  //
  // 静止时：
  // az ≈ -sin(pitch)
  //
  // 因此：
  // az + sin(pitch) ≈ 0
  //
  // 再乘方向参数统一为“向前加速为正”。
  // --------------------------------------------------------
  // 去重力：静止时 az≈-sin(pitch)，故 (az+sin(pitch))≈0；乘方向系数后“向前加速为正”。
  // 注意这里用融合后的 pitch（已含毛刺抑制），并把结果限幅 ±IMU_ACCEL_CLAMP_G 再低通。
  float pitchRad = pitch * DEG_TO_RAD;
  imuForwardAccelG = IMU_FORWARD_ACCEL_DIRECTION * (az + sinf(pitchRad));
  // 尖峰限幅
  if (imuForwardAccelG > IMU_ACCEL_CLAMP_G) {
    imuForwardAccelG = IMU_ACCEL_CLAMP_G;
  }
  if (imuForwardAccelG < - IMU_ACCEL_CLAMP_G) {
    imuForwardAccelG = - IMU_ACCEL_CLAMP_G;
  }
  // 轻度低通
  imuForwardAccelFilteredG = (1.0f - IMU_ACCEL_LPF_ALPHA) * imuForwardAccelFilteredG + IMU_ACCEL_LPF_ALPHA * imuForwardAccelG;
  // 根据加速度模长偏离1g的程度降低IMU预测可信度
  // 可信度分档：|a|-1g <0.04 → 1.0（满信）；<0.10 → 0.45；否则 0.12（几乎只信编码器）。
  // 该系数乘进 400Hz 速度预测增量，防止振动/冲击把速度估计带飞。
  if (accelMagnitudeError < ACC_ERR_LOW) {
    imuSpeedPredictionTrust = 1.0f;
  } else if (accelMagnitudeError < ACC_ERR_HIGH) {
    imuSpeedPredictionTrust = 0.45f;
  } else {
    imuSpeedPredictionTrust = 0.12f;
  }
  // --------------------------------------------------------
  // 7. 转向角速度
  // --------------------------------------------------------
  // 转向角速度：gx 减零偏后定向；当前转向环 Kp/Kd=0，量只用于遥测与手动转向角度保护。
  gyroTurnRate = TURN_GYRO_DIRECTION * (gx - gyroXZero);

}

#if defined(ACCEL_MAG_LPF_HOST_TEST_HOOK)
// 主机夹具专用：把加速度模长低通状态复位到上电初值，让每个回归场景从同一初值开始
// （避免上一场景的 ‖a‖ 残余污染下一场景）。生产构建不定义该宏 ⇒ 本函数整段不编译，不占 Flash/RAM。
// 调用方：test/attitude_host/attitude_guard_test.cpp 的 reset()。
void resetAccelMagLowpassForTest() {
  s_accelMagFiltered = 1.0f;
  s_accelMagFilterInit = false;
  accelMagnitudeErrorFiltered = 0.0f;
}

// 主机夹具专用：读滤后误差（验证 learnBias 的模长门限是否打开）。生产构建不编译。
float accelMagErrorFilteredForTest() { return accelMagnitudeErrorFiltered; }
#endif

}  // namespace control
