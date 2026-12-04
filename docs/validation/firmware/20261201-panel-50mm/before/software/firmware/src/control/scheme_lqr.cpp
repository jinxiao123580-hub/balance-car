// ============================================================
// control/scheme_lqr.cpp — kamilpinas12/Self_Balancing_Robot LQR 5 状态反馈的逐行迁移（scheme 2）
//
// 参考：https://github.com/kamilpinas12/Self_Balancing_Robot
//       branch=master, HEAD=df098b1af9ceecce6faafd70f22eabe93a4600c3
//       取证副本：D:/Deepseek Harness/.dsh-tmp/kamil/src/robot_stm/Core/
//       控制律：Core/Src/robot.c:54-108 control_step()
//
// 两个量纲判定（推导与出处见 scheme_lqr.h 文件头的⚠①②）：
//   · 参考角度是 rad（mpu6050.c:227-245）；K1 按 rad 计；set_angle=-0.06 是 -0.06 rad 的平衡点。
//   · 参考 robot.speed 是轮角速度 ω[rad/s]（stepper_lib.c:94 与 robot.c:72 互证）；v = ω*0.03。
//
// 本文件逐行标注 [ref robot.c:NN]；无动态分配 / 无 STL / 无工程全局依赖。
// ============================================================

#include "control/scheme_lqr.h"

namespace scheme_lqr {

namespace {

// 参考 helpers.c:43-46
//   void saturation(float min, float max, float* val){ if(*val>max)*val=max; if(*val<min)*val=min; }
// 顺序敏感：先判上限再判下限；NaN 不会被改（与参考一致）。
inline void lqr_saturate(float minValue, float maxValue, float& value) {
  if (value > maxValue) value = maxValue;
  if (value < minValue) value = minValue;
}

// 参考 low_pass_filter.c:11-28（filter_init / filter）
//   filter_init(alpha) → {alpha, prev_value=0, reset=true}
//   filter(&f,new)     → reset ? (reset=false, prev=new, return new)
//                              : prev = alpha*new + (1-alpha)*prev
inline LqrFilter lqr_filter_init(float alpha) {
  LqrFilter f;
  f.alpha = alpha;  // low_pass_filter.c:12
  f.prev = 0.0f;    // low_pass_filter.c:12
  f.reset = true;   // low_pass_filter.c:12
  return f;
}

inline float lqr_filter_apply(LqrFilter& f, float newValue) {
  if (f.reset) {              // low_pass_filter.c:18
    f.reset = false;          // low_pass_filter.c:19
    f.prev = newValue;        // low_pass_filter.c:20
    return newValue;          // low_pass_filter.c:21
  }
  const float filtered = f.alpha * newValue + (1.0f - f.alpha) * f.prev;  // low_pass_filter.c:24
  f.prev = filtered;          // low_pass_filter.c:25
  return filtered;            // low_pass_filter.c:26
}

}  // namespace

// ============================================================
// lqr_reset —— = 参考 robot_init()(robot.c:30-51) + robot_start()(robot.c:111-133) 的状态部分
// ============================================================
void lqr_reset(LqrState& s) {
  // robot_start()：robot.c:118-121
  s.speed = 0.0f;        // robot.c:118
  s.prevAngle = 0.0f;    // robot.c:119
  s.prevPos = 0.0f;      // robot.c:120
  s.posInt = 0.0f;       // robot.c:121
  // robot_start()：robot.c:123-125
  s.setPos = 0.0f;       // robot.c:123  robot.set_pos = 0
  s.posError = 0.0f;     // robot.c:125  robot.pos_error = 0
  // 诊断量（参考未显式清，清掉避免首帧脏值）
  s.speedDelta = 0.0f;
  s.dAngle = 0.0f;
  s.dPos = 0.0f;
  // robot_init()：robot.c:48-49；robot_start()：robot.c:130-131 再 reset 一次
  s.filterAngle = lqr_filter_init(LQR_ANGLE_RATE_FILTER_ALPHA);  // robot.c:48
  s.filterPos = lqr_filter_init(LQR_POS_RATE_FILTER_ALPHA);      // robot.c:49
  // robot_start()：robot.c:127-128
  s.linkWatchdog = 0;    // robot.c:128
  s.linkLost = false;    // = robot.controller_connected = 0（robot.c:127）
  s.watchdogArmed = false;
  // 分频器（参考无）
  s.decimAccumS = 0.0f;
  s.lastOutMps = 0.0f;
  s.decimSteps = 0;
}

// ============================================================
// lqr_notify_command —— 参考 communication_interface.c:74（收到任意控制包清看门狗）
// ============================================================
void lqr_notify_command(LqrState& s) {
  s.linkWatchdog = 0;      // communication_interface.c:74
  s.linkLost = false;      // = 参考下一次写 controller_connected=1 的效果
  s.watchdogArmed = true;  // 我们新增：接过包才启用 20 拍失联判定，避免未接入时误断链
}

// ============================================================
// lqr_update —— 参考 control_step()，robot.c:54-108 逐行
// ============================================================
float lqr_update(LqrState& s, const LqrInput& in, float dt) {
  // dt 兜底：参考只有 TIME_DELTA；非正/NaN 时退回参考周期，保证积分方向正确。
  if (!(dt > 0.0f) || !(dt < 1.0f)) dt = LQR_REF_TIME_DELTA_S;

  // ---------------- [ref robot.c:56-67] 遥控失联看门狗 ----------------
  // 注意 !s.linkLost：参考看门狗触发时把 robot.controller_connected 本身清 0，后续拍自然断开，
  // 直到 execute_command() 收到新包再置 1（lqr_notify_command 负责复arm）。
  bool connected = in.controllerConnected && !s.linkLost;  // robot.c:56
  float setSpeed = in.setSpeedMps;                          // robot.c:64 失联时清 0
  if (connected) {
    s.linkWatchdog++;                                      // robot.c:58
    if (s.watchdogArmed && s.linkWatchdog > LQR_CONNECTION_LOST_TICKS) {  // robot.c:59
      s.linkLost = true;                                   // robot.c:61 controller_connected = 0
      s.linkWatchdog = 0;                                  // robot.c:62
      // robot.c:63 set_rotate_speed = 0 —— 差模转向不在本模块（见 .h）
      setSpeed = 0.0f;                                     // robot.c:64
      s.setPos = in.posMeters;                             // robot.c:65 set_pos = robot.pos
      connected = false;                                   // 本拍后续按未连接走
    }
  }

  // ---------------- [ref robot.c:69-73] 微分/位置反馈 ----------------
  // robot.c:69 先写"差分角速度"，robot.c:70 立即被 filter 覆盖 ⇒ 参考里是死代码（保留示对应）。
  s.dAngle = (in.pitchDeg - s.prevAngle) / dt;                                 // robot.c:69（死代码）
  // robot.c:70 `d_angle = filter(&d_angle_filter, -mpu.gy*DEG2RAD)`。
  // 参考的负号是其 MPU 陀螺极性补丁（mpu_calc_x_angle 用 -gy 积分角度，mpu6050.c:245）；
  // 本接口 gyroRateDps 的语义已定义为 d(pitchDeg)/dt，极性已吸收，故这里直接乘 DEG2RAD。
  s.dAngle = lqr_filter_apply(s.filterAngle, in.gyroRateDps * LQR_DEG2RAD);     // robot.c:70
  // robot.c:71 参考 pos = stepper1.step_counter*STEP2METERS（命令步数）；我们用编码器实测位移 [m]，
  // 换算见 .h 的 lqr_position_from_encoder_counts()。
  const float pos = in.posMeters;                                              // robot.c:71
  // robot.c:72 d_pos = filter(speed*WHEEL_RADIUS)，alpha=1 ⇒ 直通 = ω*r = 线速度 [m/s]
  s.dPos = lqr_filter_apply(s.filterPos, s.speed * LQR_WHEEL_RADIUS_M);        // robot.c:72
  // robot.c:73 位置误差：用**上一拍**留下的 set_pos（先算误差、后更新 set_pos，顺序敏感）
  s.posError = s.setPos - pos;                                                 // robot.c:73

  // ---------------- [ref robot.c:75-78] 遥控在线：位置给定跟随 + 积分清零 ----------------
  if (connected) {
    // robot.c:76 set_pos = pos + set_speed*0.05（0.05s 前瞻；原式注释里还有 (set_speed-d_pos)*TIME_DELTA）
    s.setPos = pos + setSpeed * LQR_SETPOINT_LOOKAHEAD_S;                      // robot.c:76
    s.posInt = 0.0f;                                                           // robot.c:77
  }

  // robot.c:80 位置积分（负号原样；connected 分支里 posInt 先清 0 再减一拍，参考同）
  s.posInt -= s.posError * dt;                                                 // robot.c:80

  // ---------------- [ref robot.c:83-93] LQR 5 状态合成 ----------------
  lqr_saturate(-LQR_POS_ERROR_SAT_M, LQR_POS_ERROR_SAT_M, s.posError);         // robot.c:83

  // robot.c:85-89。★ 角度项必须 rad：参考 x_angle 是 rad（mpu6050.c:227-245），K1 按 rad 整定；
  // 我们输入是 deg，所以乘 DEG2RAD。位置/积分项乘 LQR_POS_FEEDBACK_SIGN（默认 +1 = 参考原样）。
  const float angleErrorRad = (in.setAngleDeg - in.pitchDeg) * LQR_DEG2RAD;
  s.speedDelta = angleErrorRad * LQR_K1                                          // robot.c:85
               - s.dAngle * LQR_K2                                              // robot.c:86
               + (LQR_POS_FEEDBACK_SIGN * s.posError) * LQR_K3                   // robot.c:87
               + (setSpeed * 0.0f - s.dPos) * LQR_K4                            // robot.c:88（set_speed*0 原样）
               - (LQR_POS_FEEDBACK_SIGN * s.posInt) * LQR_K5;                    // robot.c:89

  lqr_saturate(-LQR_SPEED_DELTA_SAT, LQR_SPEED_DELTA_SAT, s.speedDelta);       // robot.c:91

  // robot.c:93 速度状态积分（**无 dt 因子** ⇒ 必须按参考 100Hz 节拍调用，见 .h）
  s.speed += s.speedDelta * LQR_METERS2RAD;                                    // robot.c:93

  // ---------------- [ref robot.c:96-101] 转向与执行器 ----------------
  // robot.c:96-98 算了 tmp_rotate_speed/max_rotate_speed，但 robot.c:100-101 实际下发未限幅的
  // robot.set_rotate_speed（参考自身 bug）。我们的差模转向由 remote::turnOffset() 在 mixMotors 合成，
  // 这里只输出共模轮速。

  // ---------------- [ref stepper_lib.c:84] 执行器 ±max_speed 钳位 ----------------
  // 参考钳位在 stepper_set_speed()（stepper_lib.c:84），robot.speed 本身不钳 ⇒ wind-up。
  // 默认等价钳在状态上（见 .h 的 LQR_CLAMP_STATE_TO_REF_MAX 说明）。
  if (LQR_CLAMP_STATE_TO_REF_MAX) {
    lqr_saturate(-LQR_REF_MAX_SPEED_RAD_S, LQR_REF_MAX_SPEED_RAD_S, s.speed);  // stepper_lib.c:84
  }
  float omegaCmd = s.speed;                                                    // robot.c:100/101 的 robot.speed
  lqr_saturate(-LQR_REF_MAX_SPEED_RAD_S, LQR_REF_MAX_SPEED_RAD_S, omegaCmd);   // stepper_lib.c:84（命令侧）

  // ---------------- [ref robot.c:103-107] 收尾 ----------------
  // robot.c:103 robot.data_ready = 0 —— 主循环调度标志，本模块无此概念（调用端管）
  s.prevAngle = in.pitchDeg;   // robot.c:106
  s.prevPos = pos;             // robot.c:107（参考只写不读，保留示对应）
  s.decimSteps++;              // 诊断

  // 对外返回轮缘线速度给定。LQR_OUTPUT_SIGN 的 -1 由本固件 scheme 0 直立 PD（已知稳定）与
  // 参考角度环负反馈两条事实推出，完整推导见 .h 的 LQR_OUTPUT_SIGN 注释。
  return LQR_OUTPUT_SIGN * (omegaCmd * LQR_WHEEL_RADIUS_M);
}

// ============================================================
// lqr_step_decimated —— 400Hz/200Hz 主环 → 100Hz 参考节拍
// ============================================================
float lqr_step_decimated(LqrState& s, const LqrInput& in, float callDt, bool* stepped) {
  if (!(callDt > 0.0f) || !(callDt < 1.0f)) callDt = LQR_REF_TIME_DELTA_S;
  if (stepped) *stepped = false;

  s.decimAccumS += callDt;
  unsigned guard = 0;
  // 每满 10ms 推进一拍；guard 防"长时间停拍后补拍风暴"（最多补 4 拍，其余丢弃）
  while (s.decimAccumS >= LQR_REF_TIME_DELTA_S && guard < 4) {
    s.decimAccumS -= LQR_REF_TIME_DELTA_S;
    s.lastOutMps = lqr_update(s, in, LQR_REF_TIME_DELTA_S);
    guard++;
    if (stepped) *stepped = true;
  }
  if (guard >= 4 && s.decimAccumS >= LQR_REF_TIME_DELTA_S) s.decimAccumS = 0.0f;
  return s.lastOutMps;
}

// ============================================================
// lqr_speed_to_hz —— 我们的执行器换算（1 STEP = 0.0625mm，cfg.h:406）
// ============================================================
float lqr_speed_to_hz(float speed_mps) {
  float hz = speed_mps * LQR_FW_HZ_PER_MPS;                    // = speed_mps/0.0000625 = ×16000
  lqr_saturate(-LQR_FW_MAX_STEP_HZ, LQR_FW_MAX_STEP_HZ, hz);   // cfg.h:407 MAX_STEP_HZ=20000
  return hz;
}

// ============================================================
// lqr_apply_actuator_deadband —— 复刻参考 stepper_lib.c:86
// ============================================================
float lqr_apply_actuator_deadband(float speed_mps) {
  if (speed_mps < LQR_REF_DEADBAND_MPS && speed_mps > -LQR_REF_DEADBAND_MPS) return 0.0f;
  return speed_mps;
}

}  // namespace scheme_lqr
