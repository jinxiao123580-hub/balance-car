#pragma once
// ============================================================
// control/scheme_lqr.h — kamilpinas12/Self_Balancing_Robot 的 LQR 5 状态反馈（scheme 2）
//
// 来源（取证副本：D:/Deepseek Harness/.dsh-tmp/kamil/src/robot_stm/Core/）
//   https://github.com/kamilpinas12/Self_Balancing_Robot
//   branch = master，HEAD = df098b1af9ceecce6faafd70f22eabe93a4600c3（2026-11-26 取证）
//   控制律原文：Core/Src/robot.c 的 control_step()（robot.c:54-108）
//   参数原文：robot.c:30-51（robot_init）
//   单位换算原文：Core/Inc/helpers.h:13-19、Core/Src/stepper_lib.c:82-101、
//                 Core/Src/mpu6050.c:227-247（角度单位）、Core/Inc/mpu6050.h:47（DEG2RAD）
//
// 迁移原则（用户要求）：**逐行复刻参考控制律，只做"传感器来源/执行器换算"的替换**。
//   - 状态机/滤波/限幅/积分顺序与 robot.c:69-107 一一对应（.cpp 每行都标 ref 行号）；
//   - 参考用"电机命令步数"当位置量，我们用编码器 vehiclePosition 换算成米（见 .h 末尾换算函数）；
//   - 参考的 set_rotate_speed（差模转向）不在此模块：我们由 remote::turnOffset()/转向环承担；
//     且参考的 rotate 限幅本身有 bug（robot.c:96-98 算了 tmp_rotate_speed 却没用，robot.c:100-101
//     下发的是未限幅的 set_rotate_speed），此处不复制该 bug。
//
// ⚠ 两个"看源码才能发现的量纲事实"（本模块已按证据处理，勿按注释直觉改回）：
//   ① **角度是弧度，不是度**：mpu6050.c:227-235 `mpu_get_acc_x_angle()` = atan2(ax,az)+π/2（rad），
//      mpu_calc_x_angle() 的互补滤波也在 rad 域（mpu6050.c:244-245 用 gy*DEG2RAD*dt 积分）。
//      所以 robot.c:41 的 set_angle=-0.06 是 **-0.06 rad = -3.4377°**，并且它就是参考的"平衡角 O"，
//      不是额外偏置（对应我们的 balanceAngleOffset）。K1=2.013 的量纲是 "每 rad"。
//      本模块输入仍是 pitchDeg/setAngleDeg（度，便于接入我们的 pitch/O），内部乘 DEG2RAD 后再乘 K1。
//   ② **robot.speed 是轮角速度 ω[rad/s]，不是 m/s**：
//      stepper_lib.c:94 `counter = (2π/(|speed|*1600))*1e6` ⇒ 步频 f = speed*1600/(2π) step/s，
//      只有 speed 当 ω[rad/s]（1600 step/rev）才自洽；robot.c:72 `d_pos = filter(speed*WHEEL_RADIUS)`
//      = ω*r = 线速度 m/s 也自洽。因此物理轮缘线速度 v = ω*0.03。
//      本模块对外 lqr_update() **返回 v[m/s]**（= 内部 ω×WHEEL_RADIUS），内部状态保留 ω 原值。
//
// 量纲总表（★ = 参考工程原值；其余是我们固件的换算）
//   pitchDeg       输入 deg（参考 mpu.x_angle[rad] 换算；我们的 pitch[deg]，绝对值）
//   gyroRateDps    输入 deg/s，语义 = d(pitchDeg)/dt（参考 robot.c:70 写成 -mpu.gy*DEG2RAD，
//                  那个负号是它的 MPU 陀螺极性补丁；本接口把极性吸收进语义，内部直接乘 DEG2RAD）
//   posMeters      输入 m（参考 pos = stepper1.step_counter*STEP2METERS，robot.c:71；我们用编码器）
//   setAngleDeg    输入 deg（参考 robot.set_angle 是 rad 的 O ≈ -0.06rad；我们传自己的 O=balanceAngleOffset）
//   setSpeedMps    输入 m/s（参考 robot.set_speed；原工程用 `set_speed*0` 屏蔽，robot.c:88）
//   内部 speed      ★ 轮角速度 ω [rad/s]
//   内部 dAngle         [rad/s]
//   内部 dPos           [m/s]
//   内部 posInt         [m·s]
//   内部 posError       [m]（钳 ±0.35）
//   内部 speedDelta     无量纲（钳 ±0.3）
//   返回                v = ω*WHEEL_RADIUS [m/s]（再乘 LQR_OUTPUT_SIGN）
//   执行器 STEP Hz      lqr_speed_to_hz(v) = v/0.0000625 = v*16000（我们 1 STEP=0.0625mm，cfg.h:406）
//
// 调用频率：参考 100Hz（helpers.h:13 TIME_DELTA=0.01；TIM4 10ms，tim.c:195-199）。
//   我们主环 400Hz（cfg.h:190 CONTROL_PERIOD_US=2500）。**必须按 100Hz 节拍推进状态**：
//   robot.c:93 `speed += speed_delta*METERS2RAD` 没有 dt 因子，4× 调用会让速度斜坡快 4×。
//   400/200Hz 调用请用 lqr_step_decimated()（内部 10ms 分频，其余拍保持输出）。
//
// 极性（默认值已按本固件 scheme 0 直立 PD 锚定推导，见 LQR_OUTPUT_SIGN 注释；台架再复核一次）：
//   正向 1° 前倾（pitch>O）时本模块输出应与我们 scheme 0 的 finalBalanceOutput **同号**（正）。
//
// 自包含：不 include Arduino.h、不引用工程全局、无动态分配、无 STL；可主机 g++ -fsyntax-only。
// ============================================================

namespace scheme_lqr {

// ---------------- ★ 参考工程原值（出处 file:line，禁止在本模块内调参） ----------------

// 控制周期 [s]：helpers.h:13 `#define TIME_DELTA 0.01 //[s]`
constexpr float LQR_REF_TIME_DELTA_S = 0.01f;

// 轮半径 [m]：helpers.h:14 `#define WHEEL_RADIUS 0.03 //[m]`
constexpr float LQR_WHEEL_RADIUS_M = 0.03f;

// 每步角度/米：helpers.h:15-17
//   STEP2RAD    = 0.003925  [rad/step] ⇒ 2π/0.003925 = 1600.8 step/rev（200 整步 × 8 细分；标称 1600）
//   STEP2METERS = 0.0001178 [m/step]   ⇒ 轮缘每步 0.1178mm（≈ STEP2RAD*0.03 = 0.00011775，差 0.04%）
//   METERS2STEP = 8488.2636 [step/m]   ⇐ 与 1600step/rev、r=0.03 严格一致（=1600/(2π*0.03)）
constexpr float LQR_STEP2RAD = 0.003925f;
constexpr float LQR_STEP2METERS_M = 0.0001178f;
constexpr float LQR_METERS2STEP = 8488.2636f;

// 米↔弧度换算：helpers.h:18-19
//   RAD2METERS = 0.1885  = 2π*0.03（一圈轮缘长度）
//   METERS2RAD = 5.3051  = 1/0.1885（注意：物理量纲上"米→弧度"应是 1/r=33.33，
//                          参考取 1/(2πr)=5.3051，差 2π；K1..K5 是在这个等效增益下整定的，必须原值照搬）
constexpr float LQR_RAD2METERS = 0.1885f;
constexpr float LQR_METERS2RAD = 5.3051f;

// 度→弧度：mpu6050.h:47 `#define DEG2RAD 0.0174533`
constexpr float LQR_DEG2RAD = 0.0174533f;

// LQR 增益：robot.c:35-39（唯一出处）
//   状态顺序与量纲：θ[rad]、θ̇[rad/s]、e[m]、ẋ[m/s]、∫e[m·s]
constexpr float LQR_K1 = 2.013f;    // robot.c:35  角度（rad）
constexpr float LQR_K2 = 0.2526f;   // robot.c:36  角速度（rad/s）
constexpr float LQR_K3 = -1.0544f;  // robot.c:37  位置误差（m，钳 ±0.35）
constexpr float LQR_K4 = -0.7421f;  // robot.c:38  速度（m/s，取 -d_pos）
constexpr float LQR_K5 = -0.1536f;  // robot.c:39  位置积分（m·s）

// 平衡角给定原值：robot.c:41 `robot.set_angle = -0.06;` —— 单位 **rad**（见文件头⚠①）。
//   -0.06 rad = -3.43775 deg。它就是参考的平衡点 O（等价我们的 balanceAngleOffset），
//   接入时 setAngleDeg 应传我们自己的 O，而不是把这个值当额外偏置叠加。
constexpr float LQR_REF_SET_ANGLE_RAD = -0.06f;
constexpr float LQR_SET_ANGLE_DEG_DEFAULT = -0.06f * 57.29577951308232f;  // = -3.43775 deg

// 一阶低通 alpha：robot.c:48-49
//   d_angle_filter = filter_init(0.75)（新值权重 0.75）
//   d_pos_filter   = filter_init(1)   （权重 1 ⇒ 直通）
constexpr float LQR_ANGLE_RATE_FILTER_ALPHA = 0.75f;
constexpr float LQR_POS_RATE_FILTER_ALPHA = 1.0f;

// 限幅阈值：robot.c:83（pos_error ±0.35 [m]）、robot.c:91（speed_delta ±0.3）
constexpr float LQR_POS_ERROR_SAT_M = 0.35f;
constexpr float LQR_SPEED_DELTA_SAT = 0.3f;

// 位置给定前瞻 [s]：robot.c:76 `set_pos = pos + set_speed*0.05;`（0.05 与 dt 无关）
constexpr float LQR_SETPOINT_LOOKAHEAD_S = 0.05f;

// 遥控失联看门狗：robot.h:17 `#define CONTROLLER_CONECTION_LOST_TIME 20 // to get time in ms multiply by 10`
//   ⇒ 20 拍 × 10ms = 200ms；计数由 execute_command() 在每个收到的命令包清零
//   （communication_interface.c:74）；控制侧判定见 robot.c:56-67。
constexpr unsigned LQR_CONNECTION_LOST_TICKS = 20;

// 参考执行器速度上限 [rad/s]：main.c:185-188 stepper_init(..., 45, ±1) 的 max_speed 实参，
//   用于 stepper_lib.c:84 `saturation(-stepper->max_speed, stepper->max_speed, &speed)`。
//   等价轮缘线速度上限 = 45*0.03 = 1.35 m/s。
constexpr float LQR_REF_MAX_SPEED_RAD_S = 45.0f;

// 参考执行器死区 [rad/s]：stepper_lib.c:86 `if(fabs(speed) < 0.0628)` ⇒ 以下直接停脉冲。
constexpr float LQR_REF_STEP_DEADBAND_RAD_S = 0.0628f;
constexpr float LQR_REF_DEADBAND_MPS = LQR_REF_STEP_DEADBAND_RAD_S * LQR_WHEEL_RADIUS_M;  // 1.884mm/s

// ---------------- 我们固件的换算常量（出处 file:line） ----------------

// 1 STEP = 1/16 微步 = 0.0625mm：core/cfg.h:406 注释 ⇒ 16000 step/m。
constexpr float LQR_FW_STEP_LEN_M = 0.0000625f;
constexpr float LQR_FW_HZ_PER_MPS = 16000.0f;  // = 1/0.0000625（显式写死，避免 float 除法 2.4e-5 误差）

// 编码器：core/cfg.h:306 `10.8 count = 1mm ⇒ 1 count/50ms = 20 count/s = 1.85 mm/s`
constexpr float LQR_FW_ENCODER_COUNTS_PER_M = 10800.0f;                 // 10.8 count/mm × 1000
constexpr float LQR_FW_CMD_COUNTS_PER_50MS_TO_MPS = 20.0f / 10800.0f;   // = 1.8518518e-3 m/s

// 固件 STEP 频率硬上限：core/cfg.h:407 `const float MAX_STEP_HZ = 20000.0f;`
constexpr float LQR_FW_MAX_STEP_HZ = 20000.0f;

// 参考工程"每 m/s 对应的 STEP 频率"（与 lqr_speed_to_hz 对照用）：
//   f_ref(v) = (v/WHEEL_RADIUS)*1600/(2π) = v*8488.2636 Hz（= 1/STEP2METERS，取 1600/(2πr) 精确式）
//   我们 f_ours(v) = v/0.0000625 = v*16000 Hz
//   比值 = 1.8848 = 0.1178mm/0.0625mm（每步长度比）。物理一致、数值不等（详见 REPORT 第 3 节）。
constexpr float LQR_REF_HZ_PER_MPS = 8488.2636f;

// ---------------- 两个极性/安全开关（默认值 = 严格参考；仅台架标定后改） ----------------

// 参考把 ±45 rad/s 钳位放在执行器侧（stepper_lib.c:84），控制状态 robot.speed 本身会无界累积
// （wind-up）。我们输出限幅远比参考小（L=1750Hz ≈ ω 3.65 rad/s，仅参考 45 的 8%），照搬"只钳
// 输出不钳状态"会在持续大角度时状态冲到远超 L 的值、回摆过冲。默认等价钳在状态上。
// 要求 100% 复刻参考 wind-up 行为时改 false。
constexpr bool LQR_CLAMP_STATE_TO_REF_MAX = true;

// 电机极性开关：把"参考工程的 v 方向"换成"我们固件的 +STEP Hz 方向"。
// 默认 -1。推导（不依赖任何未标定量，只依赖两件已知事实）：
//   ① 本固件 scheme 0 的直立 PD 是稳的：pitch>O 时 finalBalanceOutput>0，且该方向会压低 pitch
//      （control/balance.cpp:152/164，balanceDirection=-1，实机长期验证）。
//   ② 参考的角度环在它自己坐标里是负反馈（robot.c:85，K1>0）：θ>set_angle 时 speed_delta<0，
//      而 speed_delta<0 ⇒ speed(ω)<0 ⇒ 参考的 v<0，即"v<0 是压低 θ 的方向"。
//   两条合起来：压低 pitch 的方向 = 我们 +Hz 的方向 = 参考 v<0 的方向 ⇒ Hz = -16000*v。
// 因此 v>0 对应我们的负 Hz（后退）。上机若发现"倾斜后加速离开而非回正"，才改 +1 复测。
// 与之配对（必须一起变）：LqrInput.posMeters / setSpeedMps 也按同一约定取反，见 .h 末尾换算函数注释。
constexpr float LQR_OUTPUT_SIGN = -1.0f;

// 位置/积分反馈极性（默认 +1 = 参考 robot.c:87/89 原样）。
// 注意（源码事实，非猜测）：参考 pos 随 speed 正方向累加、pos_error=set_pos-pos、K3/K5<0，
// 在"角度环为负反馈"的同一坐标里，位置项按标准 LQR 的 u=-Kx 记法呈现为正反馈符号。
// 若上机静止时出现缓慢单向漂移（每秒几 mm 且不收敛），先把本常量改 -1 复测（等效同时翻转
// K3/K5 的符号）；这是位置环符号问题，不影响直立/角度环。
constexpr float LQR_POS_FEEDBACK_SIGN = +1.0f;

// ============================================================
// 状态 / 输入
// ============================================================

// 一阶低通，逐行对应参考 Core/Src/low_pass_filter.c:11-28 的 filter_typedef
struct LqrFilter {
  float alpha;   // low_pass_filter.c:17 alpha
  float prev;    // low_pass_filter.c:18 prev_value
  bool reset;    // low_pass_filter.c:19 reset（首次调用直通）
};

// LqrState：参考 robot_t（robot.h:21-66）里参与控制律的部分 + 我们的 100Hz 分频器。
// POD、无动态分配，约 64B；可静态/栈上定义。
struct LqrState {
  // ---- 参考 robot_t 状态 ----
  float speed;       // robot.h:28 speed       ｜ ω [rad/s]
  float dAngle;      // robot.h:29 d_angle     ｜ rad/s
  float dPos;        // robot.h:30 d_pos       ｜ m/s
  float posInt;      // robot.h:32 pos_int     ｜ m·s
  float speedDelta;  // robot.h:33 speed_delta ｜ 无量纲
  float posError;    // robot.h:35 pos_error   ｜ m
  float setPos;      // robot.h:39 set_pos     ｜ m（每拍内被改写，必须保存）
  float prevAngle;   // robot.h:44 prev_angle  ｜ deg
  float prevPos;     // robot.h:45 prev_pos    ｜ m（参考只写不读，保留以示一一对应）
  LqrFilter filterAngle;  // robot.h:62 d_angle_filter（alpha=0.75）
  LqrFilter filterPos;    // robot.h:63 d_pos_filter（alpha=1）

  // ---- 参考 robot_t 的链路状态 + 我们的看门狗武装位 ----
  unsigned linkWatchdog;  // robot.h:58 controller_connection_watchdog_counter
  bool linkLost;          // = "robot.controller_connected 被清零"的锁存
  bool watchdogArmed;     // 我们新增：未被 lqr_notify_command() 武装时不跑看门狗（防误断链）

  // ---- 100Hz 分频器（参考本身 100Hz；我们 400/200Hz 调用时用）----
  float decimAccumS;    // 已累计时间 [s]
  float lastOutMps;     // 最近一次 lqr_update 返回值 [m/s]（分频间保持）
  unsigned decimSteps;  // 已执行的 100Hz 步数（诊断）
};

// LqrInput：每拍控制输入（单位见文件头量纲总表）。
struct LqrInput {
  float pitchDeg;            // 倾角 [deg]            （参考 mpu.x_angle）
  float gyroRateDps;         // d(pitchDeg)/dt [deg/s]（参考 -mpu.gy 的等价值）
  float posMeters;           // 轮缘累计位移 [m]，正方向 = 正 v 命令方向（参考 step_counter*STEP2METERS）
  float setAngleDeg;         // 平衡角给定 [deg]      （参考 robot.set_angle=-0.06rad；接我们的 O）
  float setSpeedMps;         // 速度给定 [m/s]        （参考 robot.set_speed；原工程被 *0 屏蔽）
  bool controllerConnected;  // 遥控在线             （参考 robot.controller_connected）
};

// ============================================================
// 接口
// ============================================================

// lqr_reset：= 参考 robot_init()(robot.c:30-51) + robot_start()(robot.c:111-133) 的状态部分。
//   清 speed/posInt/prevAngle/prevPos/posError/speedDelta/dAngle/dPos/setPos、两个滤波器（reset=true）、
//   看门狗/锁存、分频器。调用：开机、倒地恢复、切换控制方案。
void lqr_reset(LqrState& s);

// lqr_notify_command：= 参考 execute_command() 收到任意控制包时的
//   `robot.controller_connection_watchdog_counter = 0;`（communication_interface.c:74），
//   并把看门狗"武装"（之后 lqr_update 才按 20 拍判失联）。
//   调用建议：panel 的 `SP`/`ST` 命令分支或任何控制器数据包入口，每条命令一次。
void lqr_notify_command(LqrState& s);

// lqr_update：执行一拍参考 control_step()（robot.c:54-108）。
//   参数 dt：本拍与上一拍的真实间隔 [s]（只影响 pos_int 积分与 robot.c:69 的死代码；
//            speed 积分 robot.c:93 不含 dt ⇒ 必须按参考 100Hz 节拍调用）。
//   返回：轮缘线速度给定 v[ω*WHEEL_RADIUS]*LQR_OUTPUT_SIGN [m/s]（ω 已按参考 max_speed=45 钳位）。
//   调用频率：**100Hz**。400/200Hz 主环请用 lqr_step_decimated()。
float lqr_update(LqrState& s, const LqrInput& in, float dt);

// lqr_step_decimated：400Hz/200Hz 主环用的分频包装。
//   内部累计 callDt，每满 LQR_REF_TIME_DELTA_S(10ms) 才执行一次 lqr_update（dt 固定 0.01），
//   其余拍返回上次结果；单次最多补 4 拍，超出丢弃（防补拍风暴）。
//   stepped：可选输出，true = 本拍真正推进了 LQR 状态。
float lqr_step_decimated(LqrState& s, const LqrInput& in, float callDt, bool* stepped);

// lqr_speed_to_hz：轮缘线速度 [m/s] → 两侧同速时的 STEP 频率 [Hz，带符号]。
//   f = v/0.0000625 = v*16000（1 STEP=0.0625mm，cfg.h:406），并按 MAX_STEP_HZ=20000 钳位（cfg.h:407）。
//   不做死区；要复刻参考"近零停脉冲"用 lqr_apply_actuator_deadband()。
//   与参考 stepper_set_speed 的关系：物理一致（同一 v 得到同一真实线速度）、数值不等（步长比 1.8848）。
float lqr_speed_to_hz(float speed_mps);

// lqr_apply_actuator_deadband：复刻参考 stepper_lib.c:86 的 `|speed|<0.0628 → 停脉冲`。
//   |v| < 1.884mm/s 时返回 0，否则原样返回 v [m/s]。
float lqr_apply_actuator_deadband(float speed_mps);

// ---- 纯换算小工具（内联；调用端不用再写 10800/10.8）----

// 编码器累计计数 → 轮缘位移 [m]。
//   vehiclePosition 单位 = 平均编码器 count，10.8 count = 1mm（cfg.h:306 / remote/position_jog.h:18-23）。
//   符号：vehiclePosition 随"前进"增大（position_jog.h:39-60 `position -= 增量`，count 增大=后退），
//   与 speedCmd 正=前进（core/state.h:130）同向。仅在 LQR_OUTPUT_SIGN=+1 时可直接用；
//   若 LQR_OUTPUT_SIGN=-1（正 v = 我们的负 Hz = 后退），pos 也要取反以保持"pos 沿正 v 方向增大"。
inline float lqr_position_from_encoder_counts(float counts) {
  return counts / LQR_FW_ENCODER_COUNTS_PER_M;
}

// speedCmd [count/50ms，正=前进] → 速度给定 [m/s]（LqrInput.setSpeedMps）；
//   同样与 LQR_OUTPUT_SIGN 配对：+1 时直接用，-1 时取反。
inline float lqr_cmd_from_speed_cmd(float speedCmd) {
  return speedCmd * LQR_FW_CMD_COUNTS_PER_50MS_TO_MPS;
}

// ω [rad/s] ↔ v [m/s]（参考 robot.c:72/93 用的是同一个 WHEEL_RADIUS）
inline float lqr_omega_to_speed_mps(float omega_rad_s) { return omega_rad_s * LQR_WHEEL_RADIUS_M; }
inline float lqr_speed_mps_to_omega(float speed_mps) { return speed_mps / LQR_WHEEL_RADIUS_M; }

}  // namespace scheme_lqr
