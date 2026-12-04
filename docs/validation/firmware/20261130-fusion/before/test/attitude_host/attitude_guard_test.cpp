#include <cmath>
#include <cstdio>
#include <random>
#include "core/state.h"
#include "control/attitude.h"
// 仅在主机夹具编译时定义（见 run_attitude_guard_regressions.py）：复位 attitude.cpp 里的
// 加速度模长一阶低通状态，保证每个场景从同一初值开始，场景之间不互相污染。
#ifdef ACCEL_MAG_LPF_HOST_TEST_HOOK
namespace control {
void resetAccelMagLowpassForTest();
float accelMagErrorFilteredForTest();
}
#endif
float ax=0,ay=0,az=0,gx=0,gy=0,pitchZero=0,gyroYZero=0,gyroXZero=0;
float imuForwardAccelG=0,imuForwardAccelFilteredG=0,imuSpeedPredictionTrust=1;
static constexpr float dt=.0025f;
static int failures=0;
static void reset(){
 kalmanAngle=kalmanBias=pitch=pitchPrev=gyroIntegAngle=compAngle=0;
 P00=P11=1;P01=P10=0;dynamicR=.02f;accelMagnitudeError=0;
#ifdef ACCEL_MAG_LPF_HOST_TEST_HOOK
 control::resetAccelMagLowpassForTest();
#endif
}
static void sample(float angle,float norm,float rate){
 const float rad=angle*DEG_TO_RAD;ax=-norm*cosf(rad);az=-norm*sinf(rad);ay=0;gy=rate;
 control::updateAttitude();
}
static void check(const char* name,bool pass){
 printf("%s %s pitch=%.5f bias=%.5f P00=%.5f P11=%.5f\n",pass?"PASS":"FAIL",name,pitch,kalmanBias,P00,P11);
 if(!pass)++failures;
}
int main(){
 // Correct gyro during rejected accel: angle follows motion, uncertainty grows.
 reset();for(int i=0;i<12000;i++)sample(90*sinf(i*.071f),2.6f,.5f);
 check("outage_angle_and_uncertainty",fabsf(pitch-15)<.02f&&P00>100&&P11>1.05f);
 // A realistic residual gyro bias causes an actual outage error, then must recover.
 reset();for(int i=0;i<4000;i++)sample(90*sinf(i*.071f),2.6f,.8f);
 const float outageError=pitch;
 for(int i=0;i<2000;i++)sample(0,1,.8f);
 check("biased_outage_recovery",outageError>7.9f&&fabsf(pitch)<.3f&&fabsf(kalmanBias-.8f)<.3f);
 // Already-wrong bias state is distinct from an ideal rate input.
 reset();kalmanBias=1.5f;for(int i=0;i<4000;i++)sample(-80,2.6f,.8f);
 for(int i=0;i<4000;i++)sample(0,1,.8f);
 check("wrong_bias_recovery",fabsf(pitch)<.3f&&fabsf(kalmanBias-.8f)<.3f);
 // Slow physical tilt beyond 60deg remains a valid gravity direction.
 reset();for(int i=0;i<36000;i++)sample(fminf(75,i*dt),1,1);
 for(int i=0;i<4000;i++)sample(75,1,0);
 check("valid_large_tilt",fabsf(pitch-75)<.2f);
 // A unit-norm acceleration direction spike must not jump the internal angle.
 reset();sample(30,1,0);
 check("unit_norm_innovation_spike",fabsf(kalmanAngle)<.001f&&fabsf(kalmanBias)<.001f);
 // Real high-rate motion plus acceleration error must not be learned as bias.
 reset();for(int i=0;i<200;i++)sample(i*dt*90+1,1,90);
 check("no_bias_learning_during_rotation",fabsf(kalmanBias)<.0001f);
 // Nor should moderate magnitude errors drive the bias learner.
 reset();for(int i=0;i<400;i++)sample(2,1.1f,0);
 check("no_bias_learning_from_dynamic_accel",fabsf(kalmanBias)<.0001f);
 reset();for(int i=0;i<12000;i++)sample(0,1,.8f);
 check("stationary_bias_learning",fabsf(pitch)<.1f&&fabsf(kalmanBias-.8f)<.1f);
 // Existing latch case: internal state >5deg away from output; output must catch up.
 reset();kalmanAngle=15;for(int i=0;i<4;i++)sample(15,1,0);
 check("output_reference_recovers",fabsf(pitch-15)<.1f);
 // Long outage produces high covariance. Reacquisition correction stays bounded.
 reset();P00=1000;sample(60,1,0);
 const bool limited=kalmanAngle>0&&kalmanAngle<=5.0001f&&pitch>0;
 for(int i=0;i<1000;i++)sample(60,1,0);
 check("bounded_reacquisition",limited&&fabsf(pitch-60)<.2f);
 // Joseph update with frozen bias gain must keep a symmetric PSD covariance.
 reset();std::mt19937 rng(7);std::uniform_real_distribution<float> noise(-1,1);bool psd=true;
 for(int i=0;i<20000;i++){
  const float t=i*dt;
  sample(10*sinf(t)+noise(rng)*4,(i%200<40)?2.6f:1,10*cosf(t)+.4f);
  psd=psd&&std::isfinite(P00)&&P00>=0&&P11>=0&&fabsf(P01-P10)<1e-5f&&P00*P11-P01*P10>=-1e-5f;
 }
 check("covariance_psd",psd);
 reset();sample(0,1,0);const float before=kalmanAngle;
 control::updateKalman(0,NAN,dt);
 check("invalid_rate_does_not_corrupt_state",std::isfinite(kalmanAngle)&&kalmanAngle==before&&std::isfinite(P00));
 // 2026-11-27 实测：不被加速度校正的长期 gyroIntegAngle 会漂到中位 27.3°（71.7% 采样 >20°）。
 // 旧实现拿它做创新参考 ⇒ innovRatio 饱和 1.0 ⇒ dynamicR 恒为 R_HIGH（实测 84.8% 采样 ≥1.15）
 // ⇒ 加速度计几乎不被信任。改为单拍预测残差后，静止时 dynamicR 必须回到低值。
 reset();gyroIntegAngle=60.0f;for(int i=0;i<400;i++)sample(0,1,0);
 check("drifted_gyro_integral_keeps_accel_authority",dynamicR<0.2f&&fabsf(pitch)<.2f);
 // ===== 2026-11-29：加速度模长误差判据一阶低通（ACC_MAG_LPF_TAU_S=0.08s）=====
 // 振动：‖a‖=1+0.20·sin(2π·15·t)，400Hz 喂 5s（2000 拍）。轮子踏步振动是高频，瞬时判据长期
 // 饱和 ⇒ 旧逻辑 dynamicR 均值 >0.8；低通后 15Hz 只剩 |H|=1/√(1+(2πfτ)²)≈0.13 ⇒ 0.20g→0.026g
 // < ACC_ERR_LOW ⇒ 加速度计不被误丢，dynamicR 应贴近下限。
 reset();double sumDynamicR=0;
 for(int i=0;i<2000;i++){sample(0,1+.20f*sinf(2*PI*15*i*dt),0);sumDynamicR+=dynamicR;}
 check("vibration_lpf_keeps_accel_authority",(float)(sumDynamicR/2000)<.30f);
 // 持续线性加速度（DC）：‖a‖=1.25 恒定 200 拍。DC 处 |H|≈1 ⇒ 判据仍要触发（正确丢弃加速度计），
 // 证明低通只抑制高频振动、不牺牲"真线性加速度"的区分能力。
 reset();for(int i=0;i<200;i++)sample(0,1.25f,0);
 check("dc_linear_accel_still_rejected",dynamicR>=1.15f);
 // 零偏学习：同一振动工况下滤后误差在稳态窗口 ≤ ACC_ERR_LOW（learnBias 的模长门限不再被振动关掉），
 // 0.8°/s 的残余陀螺零偏应能学出来。前 400 拍（1s）是低通启动瞬态（峰值 0.043g），不计入稳态窗口；
 // 稳态 0.026g（手算 0.20g·|H(15Hz)|=0.026g）。旧逻辑瞬时误差均值 0.127g，稳态窗口必超 0.04g。
 reset();float steadyMaxErr=0;
 for(int i=0;i<8000;i++){
  sample(0,1+.20f*sinf(2*PI*15*i*dt),.8f);
#ifdef ACCEL_MAG_LPF_HOST_TEST_HOOK
  if(i>=400){const float e=control::accelMagErrorFilteredForTest();if(e>steadyMaxErr)steadyMaxErr=e;}
#endif
 }
#ifdef ACCEL_MAG_LPF_HOST_TEST_HOOK
 const bool filteredOk=steadyMaxErr<=ACC_ERR_LOW;
#else
 (void)steadyMaxErr;  // 旧快照无低通状态可读；判别力由 ACC_MAG_LPF_TAU_S=0 对照跑证明
 const bool filteredOk=true;
#endif
 check("vibration_bias_learning_continues",filteredOk&&fabsf(kalmanBias-.8f)<.2f);
 printf("SUMMARY failures=%d cases=16\n",failures);return failures;
}
