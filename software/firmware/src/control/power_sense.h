#pragma once
// ============================================================
// control/power_sense.{h,cpp} —— batch3 电源采样链（PA4 电压 / PA5 电流）
//
// 硬件（batch3.1，证据 `repair-20261130/batch3/POWER_SENSE_VERIFIED.md` +
// `batch3_1/POWER_SENSE_ERROR_BUDGET_v2.md` + `batch3_1/PROTECTION_COORDINATION.md`）：
//   电压：VBAT_IN → R30 **100k 0.1%** → PA4 → R31 **15k 0.1%** → GND；C40 100nF。
//         分压比 = (100+15)/15 = 115/15 = **7.6666667**（batch3 旧值 100k/20k=6.0 作废）。
//         12.6V→1.643V；23.3V(TVS 125°C 钳位)→3.04V；26V→**3.39V，超过 3.3V ADC 量程**。
//         电池侧 LSB = 3.3/4095×7.6667 ≈ **6.18mV**。
//   电流：R32 4mΩ 分流 → INA181A2(50V/V, REF=1.65V) → R33 1k → PA5；C41 在 R33 后。
//         0.2V/A；±5A → 0.65…2.65V。误差预算（未校准最坏≈4.84%FS）见注释/契约，不宣称精度。
//
// 本模块职责（不写虚假 SoC、不宣称已标定）：
//   1) ADC1 IN4/IN5：12bit、480 周期采样（分压源阻抗 13.04k → 需要长采样）、100Hz；
//   2) 换算（纯函数在 power_convert.h）：电压比例式、电流零点/增益；
//   3) 超量程/合理性：raw≥PWR_ADC_OVERRANGE_RAW（≈3.295V）→ **超量程/无效**，绝不当正常电压；
//      保护判据只用有效且未超量程的样本（与正常测量分开）；
//   4) 校准：**已知参考电流法**（外部电流表读数 Iref → 反算 V0），默认拒绝"ED 假零"；
//      记录存 VE 扇区 5，读写统一 CAL_SLOT_COUNT（见 power_cal_logic.h）；
//   5) 健康闸门：连续有效样本 + V/I 均有效 + 样本新鲜（power_gate.h）。
//
// 误差项（固件不补偿，只披露；batch3.1 更正版）：
//   VOS(RTI) max ±500µV（高共模条件）→ /4mΩ = **125mA**；PSRR ±40µV/V → 3.3V vs 5V 测试点 ≈68µV → 17mA；
//   分流 ±1% → 50mA@5A；增益 ±1% → 50mA@5A；小计≈242mA(4.84%FS)；另 VOS 温漂 15mA、
//   REF 分压 1.65mV→8.25mA、CMRR（84dB min→199mA 等）、噪声未计 → **不得宣称精度/SoC**。
//
// 边界：BATCH3_BOARD=0（旧板）时全为空实现，不初始化 ADC、不占 PA4/PA5、不产生 Flash/RAM 开销。
// ============================================================
#include <Arduino.h>

#include "core/cfg.h"

namespace power {

// PowerFault —— 电源侧故障码（与 control::DriverFault 分开：本模块只报判据，main 决定是否锁存 EN）。
enum PowerFault : uint8_t {
  POWER_FAULT_NONE = 0,
  POWER_FAULT_OVERCURRENT = 1,     // |I| > PWR_CURR_TRIP_A 连续确认
  POWER_FAULT_UNDERVOLTAGE = 2,    // V < PWR_VOLT_TRIP_V 连续确认（只在有效、未超量程样本上判）
  POWER_FAULT_SENSE_INVALID = 3,   // 采样无效/超量程/落轨连续 PWR_SAMPLE_INVALID_CONFIRM
};

// Sample —— 最近一次 100Hz 采样结果（已换算、已滤波）。
// 单位：voltage=V，current=A（正=放电方向，符号按 INTA181 接线，可用 PG 取反）。
struct Sample {
  float voltage;
  float current;
  uint16_t rawVoltage;
  uint16_t rawCurrent;
  bool voltageValid;       // 有效且未超量程、在 6…15V 窗内
  bool currentValid;       // 未落轨
  bool voltageOverRange;   // ADC 码 ≥ 超量程阈值（>3.3V 量程，不得当正常电压）
  bool currentOverRange;   // 电流通道落轨/饱和
  bool calibrated;         // false = 仍用标称常数（读数只能当"未标定参考"）
};

// begin —— 初始化 ADC1（显式开 GPIOA/ADC1 时钟 + PA4/PA5 模拟模式）并读回 flash 校准。
// 调用者: main.cpp setup()（driverEnableInit 之后、initMotors 之前）。
void begin();

// poll —— 100Hz 节流采样 + 滤波 + 故障确认（内部用 micros() 判周期）。
// 边界: 单次最多两次 HAL 轮询转换（各 2ms 超时）；失败立即清"连续有效样本"计数。
void poll();

// sample / fault —— 最近样本与当前已确认的电源故障。
Sample sample();
PowerFault fault();

// selfCheck —— 使能闸门：连续 ≥3 个 V/I 同时有效样本、最近有效样本 ≤100ms 新、无过流/欠压条件、
//   无已确认故障。**不接受陈旧健康读数**。
bool selfCheck();

// ---- 校准入口（只能经面板命令触发；未标定前 calibrated=false）----
// knownReferenceCalibrateCurrent —— 已知参考电流标定（取代旧 PZ 的"ED 假零"）：
//   要求外部电流表读出当前真实电流 Iref（同时刻的电池总电流），采 64 次求平均 V 反算零点。
//   参数: irefAmps=外部表读数（A，|Iref|∈[0.05,5]；0 被拒绝，因为待机负载仍流过 R32）；
//         outZeroVolt=输出标定零点（可为 nullptr）。
//   返回: false = 采样不足/落轨/异常/参数非法（不更新任何状态）。
bool knownReferenceCalibrateCurrent(float irefAmps, float * outZeroVolt);

// setCurrentGain / setVoltageRatio —— 增益/分压比标定（范围见 cfg.h；非法返回 false）。
bool setCurrentGain(float voltsPerAmp);
bool setVoltageRatio(float ratio);

// saveCalibration —— 写 flash 校准区（VE 扇区 5），回读 CRC 校验。
// 边界: 应用镜像越过扇区 5 起点 → 拒绝；槽满 → 擦扇区（≈1.1s，调用方要求车静止）。
bool saveCalibration();

// resetCalibration —— 恢复编译默认标定（RAM，不写 flash）；calibrated 置 false。
void resetCalibration();

// calibrationStored —— 本次上电是否从 flash 读回过有效 v2 校准记录（旧 v1/ratio=6 记录会被拒）。
bool calibrationStored();

// 当前生效标定值（回显用）。
float currentZeroVolt();
float currentGainVoltsPerAmp();
float voltageRatio();

// 最近一次有效样本的年龄（us；从未有样本返回 0xFFFFFFFF）。
uint32_t lastGoodSampleAgeUs();

// 换算函数（测试/标定用）。
float voltageFromRaw(uint16_t raw);
float currentFromRaw(uint16_t raw);

}  // namespace power
