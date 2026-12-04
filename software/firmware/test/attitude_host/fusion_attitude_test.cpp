#include <cmath>
#include <cstdio>
#include "control/attitude.h"

float ax=0,ay=0,az=0,gx=0,gy=0,gz=0;
float pitchZero=0,gyroYZero=0,gyroXZero=0,gyroZZero=0;
float imuForwardAccelG=0,imuForwardAccelFilteredG=0,imuSpeedPredictionTrust=1;
static const float dt=CONTROL_DT;
static int failures=0, cases=0;

static void sensors(float angle, float norm, float rate) {
  const float r=angle*DEG_TO_RAD;
  ax=-norm*cosf(r); ay=0; az=-norm*sinf(r);
  gx=gyroXZero; gy=gyroYZero+rate; gz=gyroZZero;
}
static void reset(float angle=0, float offset=0) {
  pitchZero=offset;
  gyroYZero=gyroXZero=gyroZZero=0;
  imuForwardAccelG=imuForwardAccelFilteredG=0;
  sensors(angle,1,0);
  control::initialiseAttitude(ax,ay,az);
}
static void sample(float angle,float norm=1,float rate=0) {
  sensors(angle,norm,rate);
  control::updateAttitude();
}
static void warm(float angle=0) {
  for(int i=0;i<2000;i++) sample(angle);
}
static void check(const char* name,bool pass) {
  ++cases;
  printf("%s %s pitch=%.6f acc=%.6f rate=%.6f\n",
      pass?"PASS":"FAIL",name,pitch,accPitch,gyroPitchRate);
  if(!pass) ++failures;
}

int main() {
  reset(27);
  check("boot_tilt_preserved",fabsf(pitch-27)<.02f);
  warm(27);
  check("startup_keeps_absolute_tilt",fabsf(pitch-27)<.05f);
  reset(12,3); warm(12);
  check("fixed_mount_offset_preserved",fabsf(pitch-9)<.05f&&fabsf(accPitch-9)<.01f);

  reset(); warm(); float maxError=0;
  for(int i=1;i<=24000;i++) {
    float t=i*dt;
    float target=t<=30?t:60-t;
    sample(target,1,t<=30?1:-1);
    maxError=fmaxf(maxError,fabsf(pitch-target));
  }
  check("slow_tilt_both_directions",maxError<.15f&&fabsf(pitch)<.15f&&kalmanBias==0);
  reset(); warm();
  for(int i=1;i<=4000;i++) sample(-25*sinf(i*dt),1,-25*cosf(i*dt));
  check("negative_dynamic_tracking",fabsf(pitch+25*sinf(10))<.25f);
  reset(); warm();
  for(int i=1;i<=4400;i++) sample(i*dt*10,1,10);
  check("tilt_over_90_not_folded",fabsf(pitch-110)<.15f);
  reset(150); warm(150);
  check("large_boot_tilt_not_zeroed",fabsf(pitch-150)<.1f);

  // Yaw about gravity must not change tilt: exercises both extra gyro axes.
  reset();
  const float roll=15*DEG_TO_RAD, tilt=20*DEG_TO_RAD;
  const float bx=-sinf(tilt),by=sinf(roll)*cosf(tilt),bz=cosf(roll)*cosf(tilt);
  ax=-bz;ay=by;az=bx;
  control::initialiseAttitude(ax,ay,az);
  const float projectedPitch=atan2f(-bx,bz)*RAD_TO_DEG;
  for(int i=0;i<4000;i++) {
    ax=-bz;ay=by;az=bx;
    gx=-bz*60;gy=by*60;gz=bx*60;
    control::updateAttitude();
  }
  check("combined_roll_and_yaw_axis_mapping",fabsf(pitch-projectedPitch)<.3f);

  reset(13);
  gyroXZero=.7f;gyroYZero=-.3f;gyroZZero=.9f;
  warm(13);
  check("all_three_startup_biases_applied",fabsf(pitch-13)<.05f&&gyroPitchRate==0&&gyroTurnRate==0);

  reset();warm(); sample(30);
  check("single_unit_norm_direction_spike_rejected",fabsf(pitch)<.01f);
  reset();warm();
  for(int i=0;i<100;i++) sample(30);
  const float shortBurst=pitch;
  warm();
  check("short_acceleration_burst_rejected",fabsf(shortBurst)<.02f&&fabsf(pitch)<.02f);

  // Reproduce the weak recovery scenario AFTER convergence, not at startup.
  reset();warm();
  for(int i=0;i<1600;i++) sample(30);
  const bool rejectedBeforeTimeout=fabsf(pitch)<.02f;
  for(int i=0;i<6400;i++) sample(30);
  check("persistent_30deg_error_recovers",rejectedBeforeTimeout&&fabsf(pitch-30)<.1f);
  reset();warm();
  for(int i=0;i<12000;i++) sample(fminf(50,25+.7f*i*dt));
  check("growing_direction_error_recovers",fabsf(pitch-46)<3);

  reset();warm();
  for(int i=0;i<4000;i++) sample(0,0,.8f);
  const float outagePitch=pitch;
  for(int i=0;i<4000;i++) sample(0);
  check("missing_accel_predicts_then_recovers",fabsf(outagePitch-8)<.1f&&fabsf(pitch)<.1f);
  reset();warm();
  sensors(0,1,1);ax=NAN;
  for(int i=0;i<400;i++) control::updateAttitude();
  const bool gyroContinued=std::isfinite(pitch)&&fabsf(pitch-1)<.05f&&std::isfinite(imuForwardAccelG);
  gy=NAN; const float before=pitch;control::updateAttitude();
  const bool invalidGyroHeld=pitch==before;
  warm();
  check("invalid_samples_do_not_poison_state",gyroContinued&&invalidGyroHeld&&fabsf(pitch)<.15f);

  reset();warm();
  for(int i=0;i<8000;i++) sample(0,1+.4f*sinf(2*PI*15*i*dt),.8f);
  check("vibration_and_residual_bias_bounded_without_learning",
      pitch>.8f&&pitch<2.5f&&kalmanBias==0&&dynamicR==0);
  reset(20);sample(20);
  check("forward_acceleration_interface_preserved",
      fabsf(imuForwardAccelG)<.001f&&imuSpeedPredictionTrust==1);

  printf("SUMMARY failures=%d cases=%d\n",failures,cases);
  return failures?1:0;
}
