#pragma once
// 主机数值回归用的最小 Wire 桩：attitude 纯计算链不碰 I2C。
class TwoWire {
 public:
  void begin() {}
  void setClock(uint32_t) {}
};
