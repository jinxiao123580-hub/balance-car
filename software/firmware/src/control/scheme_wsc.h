#pragma once
// ============================================================
// control/scheme_wsc.h — Wangshucai/BalanceCar 串级 PID 方案的严格迁移（scheme 1）
//
// 来源：https://github.com/Wangshucai/BalanceCar
//       文件 HARDWORD/CONTROL/control.c（本地取证副本 .dsh-tmp/wsc/control.utf8.c）
//
// 迁移原则（用户要求）：**结构与参考代码 1:1，只做量纲/参数换算**。
//   - 角度环：balance()          → Angle_PWM = 350*(Angle - ZHONGZHI) + 0*Gyro
//   - 速度环：velocity()         → Encoder = LPF(10 点均值(上一拍 Moto1+Moto2));
//                                  Integral += Encoder + Movement; clamp ±210000;
//                                  Velocity = Encoder*40/100 + Integral*0.7/100
//   - 合成  ：ISR                → Balance_PWM = Angle_PWM + Velocity_PWM;
//                                  Moto1 = Balance_PWM - Turn; Moto2 = Balance_PWM + Turn
//   - 限幅  ：Xianfu_Pwm()       → clamp ±5000（PWM 单位）
//   - 输出  ：Linear_Conversion() → 步频 ≈ 2.6 × |PWM|（我们这里只需 Hz，方向由符号决定）
//
// 与参考工程的关键差异（事实，不是设计选择）：参考工程**没有编码器**，
// 它的"速度"是自身 PWM 命令的滤波值（控制环里 `velocity(Balance_PWM, Balance_PWM)`）。
// 本模块严格照搬：速度反馈 = 上一拍电机命令，不用我们的编码器。
//
// 调用频率：参考是 200Hz（DMP 中断）。若以其它频率调用，必须传 callHz，
// 内部对积分项按 200/callHz 缩放，保证与原工程的积分速率一致。
// 本模块自包含：不依赖本工程的全局变量，不修改任何共享状态。
// ============================================================

namespace scheme_wsc {

// 原工程参数（control.c:7，原值，禁止在本文件内调参）
constexpr float WSC_BALANCE_KP = 350.0f;   // PWM / 度
constexpr float WSC_BALANCE_KD = 0.0f;     // PWM / (度/秒)（原工程为 0）
constexpr float WSC_VELOCITY_KP = 40.0f;   // 原式 Encoder*40/100
constexpr float WSC_VELOCITY_KI = 0.7f;    // 原式 Integral*0.7/100
constexpr float WSC_PWM_LIMIT = 5000.0f;   // control.c:150 Amplitude_H/L
constexpr float WSC_INTEGRAL_LIMIT = 210000.0f;  // control.c:87-88
constexpr float WSC_MOVEMENT_UNIT = 10000.0f;    // control.c Target_Velocity
constexpr float WSC_FILTER_TIMES = 10.0f;        // FILTERING_TIMES
constexpr float WSC_ENC_LPF_OLD = 0.7f;          // Encoder *= 0.7
constexpr float WSC_ENC_LPF_NEW = 0.3f;          // Encoder += Encoder_Least*0.3
constexpr float WSC_REF_HZ = 200.0f;             // 参考工程控制频率（积分速率基准）

// 量纲换算：控制.c 的 Linear_Conversion()：
//   temp = 36e6/(PRESCALER+1)/13000 * 5000/|moto|，PRESCALER=14 ⇒ 满量程 5000 ↔ 13000 步/秒
//   ⇒ 1 PWM 单位 ≈ 2.6 Hz 步频（按原工程"每次定时器翻转算一步"的口径）
constexpr float WSC_PWM_TO_HZ = 13000.0f / 5000.0f;  // = 2.6 Hz/PWM

// 面板 SP（接口语义：+ = 后退）→ Movement（原工程 ±10000 固定值，按满档 ±8 线性映射）
// 参考工程 Movement 只有 3 档（0/±10000），这里按比例迁移并在报告里注明。
constexpr float WSC_SP_FULL_SCALE = 8.0f;  // SP=±8 ↔ Movement=±10000

// 清零全部内部状态（故障复位/切换方案时调用）
void reset();

// 每控制周期调用一次。
//   pitchDeg        当前倾角（度）
//   gyroRateDps     俯仰角速度（度/秒），原工程 Kd=0 时实际不参与
//   balanceAngleDeg 平衡点（度）= 原工程 ZHONGZHI（我们的 O）
//   spInterface     面板 SP 接口值（+ = 后退），范围约 ±MAX_TARGET_FORWARD_SPEED
//   callHz          本函数的调用频率（Hz），用于把积分速率对齐到原工程 200Hz
// 输出（Hz，含符号；调用方仍需施加自己的最终限幅/停止门限）：
//   motor1Hz        左轮 STEP 频率
//   motor2Hz        右轮 STEP 频率
void update(float pitchDeg, float gyroRateDps, float balanceAngleDeg,
            float spInterface, float callHz,
            float & motor1Hz, float & motor2Hz);

}  // namespace scheme_wsc
