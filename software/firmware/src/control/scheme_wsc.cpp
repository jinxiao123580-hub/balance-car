// ============================================================
// control/scheme_wsc.cpp — Wangshucai/BalanceCar 串级 PID 方案的严格迁移（scheme 1）
// 参考：HARDWORD/CONTROL/control.c（本地取证 .dsh-tmp/wsc/control.utf8.c）
// 见 scheme_wsc.h 顶部的迁移原则；本文件只做 icon→float / PWM→Hz 的换算，
// 控制律、限幅、滤波结构、累加顺序与参考代码逐行对应。
// ============================================================
#include "control/scheme_wsc.h"

#include <math.h>

namespace scheme_wsc {
namespace {

// 迁移自 control.c 的静态状态（逐项对应，命名保留原意）
float s_velocity = 0.0f;          // control.c: velocity() 的 static float Velocity
float s_encoder = 0.0f;           // control.c: static float Encoder
float s_integral = 0.0f;          // control.c: static float Encoder_Integral
float s_balancePwmPrev = 0.0f;    // 上一拍 Balance_PWM（原 ISR 里 velocity(Balance_PWM,Balance_PWM) 的输入）
float s_speedBuf[10] = {0.0f};    // control.c: Mean_Filter() 的 static s16 Speed_Buf[FILTERING_TIMES]

// Mean_Filter()：10 点移位均值，输入是 moto1+moto2（原工程两次传同一个 Balance_PWM）
// 逐行对应 control.c:Mean_Filter()
float meanFilter(float sample) {
  for (int i = 1; i < 10; ++i) {
    s_speedBuf[i - 1] = s_speedBuf[i];
  }
  s_speedBuf[9] = sample;
  float sum = 0.0f;
  for (int i = 0; i < 10; ++i) {
    sum += s_speedBuf[i];
  }
  return sum / WSC_FILTER_TIMES;
}

float clampf(float v, float lo, float hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

}  // namespace

void reset() {
  s_velocity = 0.0f;
  s_encoder = 0.0f;
  s_integral = 0.0f;
  s_balancePwmPrev = 0.0f;
  for (int i = 0; i < 10; ++i) {
    s_speedBuf[i] = 0.0f;
  }
}

// 严格对应 control.c 的 EXTI3_IRQHandler() 一次执行：
//   Angle_PWM  = balance(Angle_Balance, Gyro_Balance);
//   velocity_PWM = velocity(Balance_PWM, Balance_PWM);
//   Turn_PWM   = 0（本迁移不启用转向）
//   Balance_PWM = Angle_PWM + velocity_PWM;
//   Moto1 = Balance_PWM - Turn_PWM;  Moto2 = Balance_PWM + Turn_PWM;
//   Xianfu_Pwm();  然后 Set_Pwm() 换成步频
void update(float pitchDeg, float gyroRateDps, float balanceAngleDeg,
            float spInterface, float callHz,
            float & motor1Hz, float & motor2Hz) {
  // ---------- ① balance(): control.c:46-53 ----------
  // Bias = Angle - ZHONGZHI;  balance = Balance_Kp*Bias + Balance_Kd*Gyro;
  const float bias = pitchDeg - balanceAngleDeg;
  const float anglePwm = WSC_BALANCE_KP * bias + WSC_BALANCE_KD * gyroRateDps;

  // ---------- ② velocity(): control.c:74-95 ----------
  // Encoder_Least = Mean_Filter(velocity_left, velocity_right);   ← 原工程两次传同一个 Balance_PWM
  // Encoder *= 0.7; Encoder += Encoder_Least*0.3;
  // Encoder_Integral += Encoder; Encoder_Integral += Movement;
  // clamp ±210000;  Velocity = Encoder*40/100 + Integral*0.7/100;
  const float encoderLeast = meanFilter(s_balancePwmPrev + s_balancePwmPrev);
  s_encoder *= WSC_ENC_LPF_OLD;
  s_encoder += encoderLeast * WSC_ENC_LPF_NEW;

  // Movement：原工程 0/±10000（遥控器阈值），这里按 SP 比例迁移（见头文件换算说明）。
  // SP 接口约定 + = 后退；参考工程 Flag_Tui（后退）对应 Movement=-10000。
  const float movement = -spInterface * (WSC_MOVEMENT_UNIT / WSC_SP_FULL_SCALE);

  // 积分速率对齐：参考工程 200Hz 每拍累加一次；本函数若在其它频率调用，按比例缩放。
  const float rateScale = (callHz > 1.0f) ? (WSC_REF_HZ / callHz) : 1.0f;
  s_integral += (s_encoder + movement) * rateScale;
  s_integral = clampf(s_integral, -WSC_INTEGRAL_LIMIT, WSC_INTEGRAL_LIMIT);

  const float velocityPwm =
      s_encoder * WSC_VELOCITY_KP / 100.0f + s_integral * WSC_VELOCITY_KI / 100.0f;

  // ---------- ③ ISR 合成（Turn_PWM = 0） ----------
  const float balancePwm = anglePwm + velocityPwm;
  float motor1Pwm = balancePwm;  // Balance_PWM - Turn_PWM
  float motor2Pwm = balancePwm;  // Balance_PWM + Turn_PWM

  // ---------- ④ Xianfu_Pwm(): control.c:139-147 ----------
  motor1Pwm = clampf(motor1Pwm, -WSC_PWM_LIMIT, WSC_PWM_LIMIT);
  motor2Pwm = clampf(motor2Pwm, -WSC_PWM_LIMIT, WSC_PWM_LIMIT);

  // 供下一拍 velocity() 使用（对应原 ISR 里 Balance_PWM 在本次调用后仍保留）
  s_balancePwmPrev = balancePwm;

  // ---------- ⑤ Set_Pwm()/Linear_Conversion(): PWM → STEP Hz ----------
  motor1Hz = motor1Pwm * WSC_PWM_TO_HZ;
  motor2Hz = motor2Pwm * WSC_PWM_TO_HZ;
}

}  // namespace scheme_wsc
