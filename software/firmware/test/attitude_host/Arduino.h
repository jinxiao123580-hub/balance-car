#pragma once
// 主机数值回归用的最小 Arduino 桩：只提供 firmware 头文件需要的类型/宏，不含任何硬件行为。
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#ifndef PI
#define PI 3.1415926535897932384626433832795f
#endif
#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.017453292519943295769236907684886f
#endif
#ifndef RAD_TO_DEG
#define RAD_TO_DEG 57.295779513082320876798154814105f
#endif

class HardwareSerial {
 public:
  void begin(unsigned long) {}
  void print(const char*) {}
  void println(const char*) {}
};

class String {};
