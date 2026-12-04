#pragma once
#include <cstdint>

namespace control {
// Diagnostic only: no waits, sample gating or changes to controller state.
struct ImuTimingStats {
  uint32_t reads=0,accReady=0,gyroReady=0,bothReady=0,noReady=0;
  uint32_t statusErrors=0,dataErrors=0,maxReadUs=0;
  uint8_t accConf=0,gyrConf=0;
  void observe(bool statusOk,uint8_t status,bool dataOk,uint32_t elapsedUs) {
    ++reads;
    if (!statusOk) ++statusErrors;
    else {
      const bool a=(status&0x80)!=0,g=(status&0x40)!=0;
      accReady+=a;gyroReady+=g;bothReady+=(a&&g);noReady+=(!a&&!g);
    }
    if (!dataOk) ++dataErrors;
    if (elapsedUs>maxReadUs) maxReadUs=elapsedUs;
  }
};
extern ImuTimingStats imuTiming;
}
