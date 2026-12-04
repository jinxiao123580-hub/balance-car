#include <cstdint>
#include <cassert>
#include <cstdio>
#include "imu_timing.h"
constexpr int BMI2_OK=0;
uint32_t clockUs=0;uint32_t micros(){uint32_t t=clockUs;clockUs+=20;return t;}
struct Mock {struct{float accelX=1,accelY=2,accelZ=3,gyroX=4,gyroY=5,gyroZ=6;}data;
int statusResult=0,dataResult=0;uint8_t status=0xC0;
int getStatus(uint8_t*p){*p=status;return statusResult;}int getSensorData(){return dataResult;}}imu;
control::ImuTimingStats imuTiming;
float ax=0,ay=0,az=0,gx=0,gy=0,gz=0;
bool readBMI270() {
  const uint32_t startedUs=micros();
  uint8_t status=0;
  const bool statusOk=imu.getStatus(&status)==BMI2_OK;
  const bool dataOk=imu.getSensorData()==BMI2_OK;
  imuTiming.observe(statusOk,status,dataOk,(uint32_t)(micros()-startedUs));
  // Observe readiness without blocking or rejecting a valid I2C read. A missing
  // DRDY bit is diagnostic evidence, not automatically a failed sample.
  if (!dataOk) return false;
  // 当前实装相对历史竖装方向前后反向：绕X(上下)轴旋转180°。
  // 因此X保持，Y/Z同时翻转；这保证加速度角与俯仰角速度符号一致。
  // 单位：加速度 g、角速度 deg/s（SparkFun 库已换算，后续融合不再换单位）。
  ax = imu.data.accelX;
  ay = - imu.data.accelY;
  az = - imu.data.accelZ;
  gx = imu.data.gyroX;
  gy = - imu.data.gyroY;
  gz = - imu.data.gyroZ;
  return true;
}
int main(){
 assert(readBMI270()&&ax==1&&ay==-2&&az==-3&&gx==4&&gy==-5&&gz==-6);
 assert(imuTiming.reads==1&&imuTiming.bothReady==1&&imuTiming.maxReadUs==20);
 imu.status=0;assert(readBMI270()&&imuTiming.noReady==1);
 imu.status=0x80;assert(readBMI270()&&imuTiming.accReady==2&&imuTiming.gyroReady==1);
 imu.statusResult=-1;assert(readBMI270()&&imuTiming.statusErrors==1);
 imu.statusResult=0;imu.dataResult=-1;imu.data.accelX=99;
 assert(!readBMI270()&&ax==1&&imuTiming.dataErrors==1);
 imuTiming.observe(true,0x40,true,100);assert(imuTiming.maxReadUs==100&&imuTiming.gyroReady==2);
 puts("PASS 6 IMU checks: flags, no-ready retains success, I2C status/data errors, mount mapping, max time");
}
