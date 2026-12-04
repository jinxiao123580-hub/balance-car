#pragma once
// ============================================================
// control/scheme_wsc.h — Wangshucai/BalanceCar 串级 PID 方案的严格迁移（scheme 1）
//
// 来源：https://github.com/Wangshucai/BalanceCar
//       文件 HARDWORD/CONTROL/control.c（本地取证副本 .dsh-tmp/wsc/control.utf8.c）
//
// 迁移原则（用户要求）：**控制结构与参考代码 1:1，只做量纲/参数换算**。
// 2026-11-26 变更：四个增益由编译期常量改为**每个控制周期从面板参数现算**
// （core/state.h 的 balanceKp / balanceKd / speedKp / speedKi；面板命令 P / D / K / I 写）。
// 控制律、限幅（±5000 / ±210000）、10 点均值、0.7/0.3 低通、累加顺序一律未改。
//   - 角度环：balance()          → Angle_PWM = Kp_pwm*(Angle - ZHONGZHI) + Kd_pwm*Gyro
//   - 速度环：velocity()         → Encoder = LPF(10 点均值(上一拍 Moto1+Moto2));
//                                  Integral += Encoder + Movement; clamp ±210000;
//                                  Velocity = Encoder*vkp/100 + Integral*vki/100
//   - 合成  ：ISR                → Balance_PWM = Angle_PWM + Velocity_PWM;
//                                  Moto1 = Balance_PWM - Turn; Moto2 = Balance_PWM + Turn
//   - 限幅  ：Xianfu_Pwm()       → clamp ±5000 PWM（×2.6 = 13000Hz，故实际由集成点的 L 限幅生效）
//   - 输出  ：Linear_Conversion() → 步频 ≈ 2.6 × |PWM|（我们这里只需 Hz，方向由符号决定）
//
// ------------------------------------------------------------
// 面板参数 → 内部增益映射表（update() 内每拍现算；面板改了下一拍即生效）
// ------------------------------------------------------------
//   面板 P (Hz/deg)            → 角度环 Kp_pwm = P / 2.6   [PWM/deg]     （参考 350 ⇔ 面板 P=910）
//   面板 D (Hz/(deg/s))        → 角度环 Kd_pwm = D / 2.6   [PWM/(deg/s)] （参考 0   ⇔ 面板 D=0）
//   面板 K                     → 速度环 vkp    = K * 400    [—]           （参考 40  ⇔ 面板 K=0.10）
//   面板 I                     → 速度环 vki    = I * 70     [—]           （参考 0.7 ⇔ 面板 I=0.01）
//   面板 L (Hz)                → 最终输出限幅（balance.cpp 集成点已有，本模块不改）
//   O（平衡点）= 参考 ZHONGZHI；SP = 速度目标；MS / ST 沿用现有语义
//   scheme 1 不使用：N / X / Y / M / J / E / SV 等（改了不影响本方案）
//
// 换算推导（系数全部来自仓库内既有事实，无新假设）：
//   ① 输出侧：本工程 1 PWM 单位 = 2.6 Hz 步频（WSC_PWM_TO_HZ，见下）。面板 P/D 的单位是
//      "最终 STEP 频率"，故面板值 ÷ 2.6 = 参考工程的 PWM 域增益（参考角度环直接输出 PWM）。
//   ② 速度环 P：参考式 `Velocity = Encoder*40/100 + ...`；本模块写成 `s_encoder*vkp/100`。
//      令两者相等 ⇒ vkp = 400*K（K=0.10 ⇒ vkp=40，与参考 40/100 完全等价）。
//   ③ 速度环 I：参考式 `... + Integral*0.7/100`；本模块写成 `s_integral*vki/100`。
//      令两者相等 ⇒ vki = 70*I（I=0.01 ⇒ vki=0.7，与参考 0.7/100 完全等价）。
//   ④ D：参考工程 Balance_Kd=0，D 没有"参考值"；换算沿用与 P 相同的输出域比例（÷2.6），
//      即面板 D 的数值继续表示"最终 STEP 频率域的阻尼"。因此**要与参考工程等价，面板 D 必须=0**。
//
// 数值域注意（照实写，别把 scheme 0 的调参经验直接搬过来）：
//   - 面板默认 P=1000 / D=100 / K=0.10 / I=0 ⇒ scheme 1 下等价 Kp_pwm=384.6、Kd_pwm=38.5、
//     vkp=40、vki=0，**并不等于参考工程**（参考 350/0/40/0.7）。要 1:1 复刻参考行为：
//     面板 P=910、D=0、K=0.10、I=0.01。首次跑 scheme 1 前先 `?` 读回实际值再决定。
//   - scheme 1 里 K / I 只是"参考系数的标度"，不参与 scheme 0 那种"修正角"计算；
//     同一个 K 数值在两个 scheme 下不可横向比较（scheme 0 量纲 deg/(count/50ms)）。
//   - 面板 P/D/K/I 写的是 RAM（cmd.cpp 只赋值、不写 flash）：重启回落闪存里的旧值；
//     调好并发 SAVE 才持久。上电先 `?` 看实际 P/D/K/I/O/L/SP，不能拿源码默认值当生效值。
//
// 与参考工程的关键差异（事实，不是设计选择）：参考工程**没有编码器**，
// 它的"速度"是自身 PWM 命令的滤波值（控制环里 `velocity(Balance_PWM, Balance_PWM)`）。
// 本模块严格照搬：速度反馈 = 上一拍电机命令，不用我们的编码器。
//
// 调用频率：参考是 200Hz（DMP 中断）。若以其它频率调用，必须传 callHz，
// 内部对积分项按 200/callHz 缩放，保证与原工程的积分速率一致。
// 本模块不写任何共享状态；只读 core/state.h 的面板参数全局量。
// ============================================================

// ============================================================
// WSC_INTERNAL_VELOCITY_LOOP：WSC 自带速度项的编译期开关（2026-11-26）
//   （platformio.ini 的 [env:wsc]/[env:wsc_orig] 用 -D 显式覆盖；不传则用下面的默认值）
//
//   1 = 原方案：WSC 内部速度环参与输出。速度反馈是**上一拍自己的 Balance_PWM**
//       （参考工程没有编码器），10 点均值 → 0.7/0.3 低通 → 积分累加；
//       面板 K/I 映射为 vkp=K*400、vki=I*70（见下方映射表）。与参考工程 1:1。
//   0 = 混合模式（本任务默认）：WSC 只做**角度 PD**（面板 P/D），内部速度项关闭
//       （vkp=vki=0，不参与输出）；速度反馈由外部 control::cascade 的**编码器速度环**
//       + **位置环**承担，其输出经 targetBalanceAngle(= O + 外环倾角修正) 作为 O 偏置
//       送入本模块（balance.cpp 的 scheme 1 调用块）。面板 K/I/N/X/Y/M/J 因此改由
//       cascade 解释，WSC 不再消费它们。
//
//   两种模式的判定方法：
//     - 看构建命令：`pio run -e wsc`（=0 混合）/ `pio run -e wsc_orig`（=1 原方案）；
//     - 看 scheme_wsc.cpp.o 反汇编：混合模式里没有 `speedKp*400` / `speedKi*70` 的
//       常量乘法（400/70 的浮点常量也不应出现在该目标文件里）；
//     - 运行时看行为：混合模式下 `SP` 只经 cascade（面板 K/I/X/N）影响目标角，
//       改 K/I 不再像原方案那样直接改变 WSC 输出增益。
//
//   与 CONTROL_SCHEME 的关系：本宏只在 CONTROL_SCHEME==1（scheme_wsc 被调用）时有意义；
//     默认 env（CONTROL_SCHEME=0）不编译 balance.cpp 里的 scheme1 调用块。
// ============================================================
#ifndef WSC_INTERNAL_VELOCITY_LOOP
#define WSC_INTERNAL_VELOCITY_LOOP 0
#endif

namespace scheme_wsc {

// 参考工程原值（control.c:7）。**仅作"参考默认值 / 换算锚点"，update() 运行期不再使用**；
// 实际增益由面板参数现算（见文件顶部映射表）。
constexpr float WSC_REF_BALANCE_KP = 350.0f;   // 参考 PWM/deg      ⇔ 面板 P=910
constexpr float WSC_REF_BALANCE_KD = 0.0f;     // 参考 PWM/(deg/s)  ⇔ 面板 D=0
constexpr float WSC_REF_VELOCITY_KP = 40.0f;   // 参考 Encoder*40/100  ⇔ 面板 K=0.10
constexpr float WSC_REF_VELOCITY_KI = 0.7f;    // 参考 Integral*0.7/100 ⇔ 面板 I=0.01
constexpr float WSC_PWM_LIMIT = 5000.0f;   // control.c:150 Amplitude_H/L
constexpr float WSC_INTEGRAL_LIMIT = 210000.0f;  // control.c:87-88
constexpr float WSC_MOVEMENT_UNIT = 10000.0f;    // control.c Target_Velocity
constexpr float WSC_FILTER_TIMES = 10.0f;        // FILTERING_TIMES
constexpr float WSC_ENC_LPF_OLD = 0.7f;          // Encoder *= 0.7
constexpr float WSC_ENC_LPF_NEW = 0.3f;          // Encoder += Encoder_Least*0.3
constexpr float WSC_SOURCE_HZ = 200.0f;          // 参考工程控制频率（积分速率基准）

// 量纲换算：控制.c 的 Linear_Conversion()：
//   temp = 36e6/(PRESCALER+1)/13000 * 5000/|moto|，PRESCALER=14 ⇒ 满量程 5000 ↔ 13000 步/秒
//   ⇒ 1 PWM 单位 ≈ 2.6 Hz 步频（按原工程"每次定时器翻转算一步"的口径）
constexpr float WSC_PWM_TO_HZ = 13000.0f / 5000.0f;  // = 2.6 Hz/PWM

// D 通道一阶低通时间常数（秒）。原因：gyroPitchRate 是原始陀螺值（attitude.cpp:157 无滤波，
// 静止噪声 RMS≈5°/s），直出结构下 D 会把它直接放大成电机抖动；D 越大抖越大。
// 低通只作用于本模块的 D 通道，不改变全局 gyroPitchRate。
//   τ=0.015s（400Hz 下 α≈0.143，截至频率≈10.6Hz）：压噪声、保相位。
//   置 0 可关闭（恢复"严格照搬参考"的无滤波行为）。
#ifndef WSC_D_LPF_TAU_S
#define WSC_D_LPF_TAU_S 0.015f
#endif

// 面板 SP（接口语义：+ = 后退）→ Movement（原工程 ±10000 固定值，按满档 ±8 线性映射）
// 参考工程 Movement 只有 3 档（0/±10000），这里按比例迁移并在报告里注明。
constexpr float WSC_SP_FULL_SCALE = 8.0f;  // SP=±8 ↔ Movement=±10000

// 清零全部内部状态（故障复位/切换方案时调用）
void reset();

// 每控制周期调用一次。
//   pitchDeg        当前倾角（度）
//   gyroRateDps     俯仰角速度（度/秒），D 项用（面板 D 默认非 0，参考工程为 0）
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
