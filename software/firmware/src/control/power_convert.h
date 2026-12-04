#pragma once
// ============================================================
// control/power_convert.h — 采样换算的纯函数（无 Arduino/HAL 依赖，可在主机单元测试）
//
// batch3.1 硬件（Codex 复核修正）：
//   电压：R30=100k 0.1% / R31=15k 0.1% → 分压比 = (100+15)/15 = 115/15 = 7.6666667（不是 6）
//         12.6V → 1.643V；23.3V(TVS 125°C 钳位) → 3.04V；26V → 3.39V（**>3.3V ADC 量程**）
//   ADC：12bit、VREF=3.3V（与分压上臂/INA REF 同源，比例式）→ 电池侧 6.18mV/LSB
//   电流：R32=4mΩ、INA181A2 50V/V、REF=1.65V → 0.2V/A；±5A → 0.65…2.65V
//
// 超量程定义：raw >= PWR_ADC_OVERRANGE_RAW（≈3.295V）视为**超量程/无效**，绝不当作正常电压；
//   保护判据（欠压/过流）只使用"有效且未超量程"的样本（与正常测量分开）。
// ============================================================
#include <cmath>
#include <cstdint>

namespace power {

// voltageOverRange — ADC 原始码是否到达/超过"超量程"阈值（对应 >3.3V 量程）。
inline bool voltageOverRange(uint16_t raw, uint16_t overRangeRaw) {
  return raw >= overRangeRaw;
}

// pinVoltFromRaw — ADC 码 → 引脚电压（V）。
inline float pinVoltFromRaw(uint16_t raw, float vref, float fullScale) {
  if (!(fullScale > 0.0f)) return 0.0f;
  return ((float) raw / fullScale) * vref;
}

// batteryVoltFromRaw — ADC 码 → 电池电压（V）。调用方必须先用 voltageOverRange 判断是否超量程。
inline float batteryVoltFromRaw(uint16_t raw, float vref, float fullScale, float divRatio) {
  return pinVoltFromRaw(raw, vref, fullScale) * divRatio;
}

// currentFromPinVolt — 引脚电压 → 电流（A），硬限幅 ±rangeA（量程外不外推）。
// 参数: pinVolt=V_PA5；zeroVolt=标定零点；voltPerAmp=增益（0.2）；rangeA=量程（5.0）。
// 边界: voltPerAmp<=0 或非有限输入 → 返回 0（调用方按采样无效处理，不得当作 0A 有效值）。
inline float currentFromPinVolt(float pinVolt, float zeroVolt, float voltPerAmp, float rangeA) {
  if (!(voltPerAmp > 0.0f)) return 0.0f;
  if (!std::isfinite(pinVolt)) return 0.0f;
  float amps = (pinVolt - zeroVolt) / voltPerAmp;
  if (!std::isfinite(amps)) return 0.0f;
  if (amps > rangeA) amps = rangeA;
  if (amps < -rangeA) amps = -rangeA;
  return amps;
}

}  // namespace power
