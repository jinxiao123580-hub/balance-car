// ============================================================
// control/power_sense.cpp —— batch3.1 电源采样链落地（PA4 电压 / PA5 电流）
// 硬件/换算/误差项/超量程定义见 control/power_sense.h；校准槽逻辑见 power_cal_logic.h；
// 健康闸门见 power_gate.h；换算纯函数见 power_convert.h。
//
// Codex 复核修正（v2）：
//   1) 校准槽：load/save 统一 CAL_SLOT_COUNT=512，读写同一套 recordValid（旧 v1/ratio=6 记录作废）；
//   2) 连续有效样本：转换失败/任一通道无效立即清零 consecutive；selfCheck 要求 V/I 均有效 + 新鲜；
//   3) 零点校准改为"已知参考电流"（拒绝 ED 下的假零）；
//   4) 故障顺序由 main 统一 driverFaultStop() 保证；本文件不再打印/刷屏；
//   5) 时钟/模拟模式显式初始化，不依赖 Arduino analog 私有路径。
// ============================================================
#include "control/power_sense.h"

#include <math.h>

#if BATCH3_BOARD

#include "control/power_cal_logic.h"
#include "control/power_convert.h"
#include "control/power_gate.h"

#ifdef STM32F4xx
#include <stm32f4xx_hal.h>
#define PWR_SENSE_HAS_HAL 1
#else
#define PWR_SENSE_HAS_HAL 0
#endif

namespace power {

#if PWR_SENSE_HAS_HAL

// ---------------- 内部状态 ----------------
static ADC_HandleTypeDef s_adc;
static bool s_ready = false;
static uint32_t s_lastPollUs = 0;
static uint32_t s_lastGoodUs = 0;
static bool s_haveGood = false;
static uint16_t s_goodSamples = 0;      // **连续** V/I 同时有效的样本数（任何失败立即归零）
static float s_voltFilt = 0.0f;
static float s_currFilt = 0.0f;
static Sample s_sample = {0.0f, 0.0f, 0, 0, false, false, false, false, false};

// 标定值（RAM 当前值；begin() 时若 flash 有有效 v2 记录则覆盖）
static float s_voltRatio = PWR_VOLT_DIV_RATIO;
static float s_currZeroVolt = PWR_CURR_ZERO_VOLT;
static float s_currVoltPerAmp = PWR_CURR_VOLT_PER_AMP;
static bool s_calibrated = false;
static bool s_calStored = false;

// 故障确认计数（100Hz 采样；过流/欠压 5 样本=50ms，无效 50 样本=500ms）
static uint16_t s_overCurrentCount = 0;
static uint16_t s_underVoltCount = 0;
static uint16_t s_invalidCount = 0;
static uint16_t s_recoverCount = 0;
static PowerFault s_fault = POWER_FAULT_NONE;

// 前向声明（实现文件后半部分的 flash 区）
static bool loadCalibrationRecord();

// ---------------- ADC ----------------
// readChannel —— 单通道单次转换（软件触发）。返回 false = 超时/配置失败。
// 480 周期采样：PCLK2/4=21MHz ADC 时钟，492 周期≈23.4µs；分压源阻抗 13.04k + C40=100nF（τ≈1.3ms）
// 要求长采样；两通道≈47µs / 10ms 周期，开销可忽略。
static bool readChannel(uint32_t channel, uint16_t & out) {
  ADC_ChannelConfTypeDef conf = {};
  conf.Channel = channel;
  conf.Rank = 1;   // F4 HAL 的规则组 rank 就是 1..16（没有 ADC_REGULAR_RANK_x 宏）
  conf.SamplingTime = ADC_SAMPLETIME_480CYCLES;
  conf.Offset = 0;
  if (HAL_ADC_ConfigChannel(&s_adc, &conf) != HAL_OK) return false;
  if (HAL_ADC_Start(&s_adc) != HAL_OK) return false;
  if (HAL_ADC_PollForConversion(&s_adc, 2) != HAL_OK) {
    HAL_ADC_Stop(&s_adc);
    return false;
  }
  out = (uint16_t) HAL_ADC_GetValue(&s_adc);
  HAL_ADC_Stop(&s_adc);
  return true;
}

// ---------------- 换算 ----------------
float voltageFromRaw(uint16_t raw) {
  return batteryVoltFromRaw(raw, PWR_ADC_VREF, PWR_ADC_FULL_SCALE, s_voltRatio);
}

float currentFromRaw(uint16_t raw) {
  const float pinVolt = pinVoltFromRaw(raw, PWR_ADC_VREF, PWR_ADC_FULL_SCALE);
  return currentFromPinVolt(pinVolt, s_currZeroVolt, s_currVoltPerAmp, PWR_CURR_RANGE_A);
}

// ---------------- 健康输入 ----------------
uint32_t lastGoodSampleAgeUs() {
  if (!s_haveGood) return 0xFFFFFFFFu;
  return (uint32_t)(micros() - s_lastGoodUs);
}

// ---------------- 故障确认 ----------------
// updateFault —— 每个样本更新确认计数；条件成立连续 N 样本才置故障，恢复连续 200ms 才撤销。
// 注意：欠压/过流判据只用"有效且未超量程"的样本；超量程本身按 invalid 处理（不会误报欠压）。
static void updateFault(bool voltValid, bool currValid, float volts, float amps) {
  const bool over = currValid && fabsf(amps) > PWR_CURR_TRIP_A;
  const bool under = voltValid && volts < PWR_VOLT_TRIP_V;
  const bool invalid = (!voltValid) || (!currValid);

  s_overCurrentCount = over ? (uint16_t)(s_overCurrentCount + 1u) : 0u;
  s_underVoltCount = under ? (uint16_t)(s_underVoltCount + 1u) : 0u;
  s_invalidCount = invalid ? (uint16_t)(s_invalidCount + 1u) : 0u;

  PowerFault next = s_fault;
  if (s_invalidCount >= PWR_SAMPLE_INVALID_CONFIRM) {
    next = POWER_FAULT_SENSE_INVALID;   // 500ms 一直无效/超量程/落轨 ⇒ 采样链故障
  } else if (s_overCurrentCount >= PWR_TRIP_CONFIRM_SAMPLES) {
    next = POWER_FAULT_OVERCURRENT;
  } else if (s_underVoltCount >= PWR_TRIP_CONFIRM_SAMPLES) {
    next = POWER_FAULT_UNDERVOLTAGE;
  } else if (!over && !under && !invalid) {
    if (++s_recoverCount >= 20u) {
      s_recoverCount = 0;
      next = POWER_FAULT_NONE;
    }
    s_fault = next;
    return;
  }
  s_recoverCount = 0;
  s_fault = next;
}

// ---------------- 初始化 ----------------
static void applyCalDefaults() {
  s_voltRatio = PWR_VOLT_DIV_RATIO;
  s_currZeroVolt = PWR_CURR_ZERO_VOLT;
  s_currVoltPerAmp = PWR_CURR_VOLT_PER_AMP;
  s_calibrated = false;
}

void begin() {
  applyCalDefaults();
  s_calStored = loadCalibrationRecord();
  if (s_calStored) s_calibrated = true;

  // 【Codex 复核项 5】不依赖 Arduino analog.cpp 的 MspInit/私有 g_current_pin：
  //   本工程没有任何 analogRead() 调用；实际链接的 HAL_ADC_MspInit 是 framework analog.cpp 的强符号，
  //   其内部用 static PinName g_current_pin（默认 NC）决定是否 pinmap —— NC 时跳过，不会改脚/开时钟。
  //   因此这里**显式**开 GPIOA/ADC1 时钟、显式把 PA4/PA5 配成模拟模式，并回读 MODER 自检。
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_ADC1_CLK_ENABLE();
  GPIOA->MODER &= ~((3UL << (4u * 2u)) | (3UL << (5u * 2u)));
  GPIOA->MODER |= ((3UL << (4u * 2u)) | (3UL << (5u * 2u)));   // PA4/PA5 = 11 模拟
  GPIOA->PUPDR &= ~((3UL << (4u * 2u)) | (3UL << (5u * 2u)));   // 无上下拉

  s_adc.Instance = ADC1;
  s_adc.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;  // 84MHz/4 = 21MHz（F407 ADC 上限 36MHz）
  s_adc.Init.Resolution = ADC_RESOLUTION_12B;
  s_adc.Init.ScanConvMode = DISABLE;
  s_adc.Init.ContinuousConvMode = DISABLE;
  s_adc.Init.DiscontinuousConvMode = DISABLE;
  s_adc.Init.NbrOfDiscConversion = 0;
  s_adc.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  s_adc.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  s_adc.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  s_adc.Init.NbrOfConversion = 1;
  s_adc.Init.DMAContinuousRequests = DISABLE;
  s_adc.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  s_ready = (HAL_ADC_Init(&s_adc) == HAL_OK);

  // HAL_ADC_Init 的 MspInit（analog.cpp，NC 分支）理论上不动脚；但仍再断言一次模拟模式，
  // 并回读确认：任何一步被别的库改掉就判定 ADC 不可用（宁可自检失败保持禁能）。
  GPIOA->MODER |= ((3UL << (4u * 2u)) | (3UL << (5u * 2u)));
  const uint32_t mode = GPIOA->MODER;
  const bool pinsAnalog = (((mode >> (4u * 2u)) & 3u) == 3u) && (((mode >> (5u * 2u)) & 3u) == 3u);
  if (!pinsAnalog) s_ready = false;

  s_lastPollUs = micros();
  s_goodSamples = 0;
  s_haveGood = false;
  s_lastGoodUs = 0;
}

// ---------------- 周期采样 ----------------
void poll() {
  if (!s_ready) return;
  const uint32_t nowUs = micros();
  if ((uint32_t)(nowUs - s_lastPollUs) < PWR_SENSE_PERIOD_US) return;
  s_lastPollUs = nowUs;

  uint16_t rawV = 0, rawI = 0;
  const bool okV = readChannel(ADC_CHANNEL_4, rawV);   // PA4
  const bool okI = readChannel(ADC_CHANNEL_5, rawI);   // PA5
  s_sample.rawVoltage = rawV;
  s_sample.rawCurrent = rawI;
  s_sample.calibrated = s_calibrated;

  // 转换失败：任何一次失败都必须把"连续有效样本"清零（旧实现漏了这一条）
  if (!okV || !okI) {
    s_goodSamples = nextGoodStreak(s_goodSamples, false);
    s_sample.voltageValid = false;
    s_sample.currentValid = false;
    s_sample.voltageOverRange = false;
    s_sample.currentOverRange = false;
    updateFault(false, false, s_voltFilt, s_currFilt);
    return;
  }

  const bool railV = (rawV <= 3u);
  const bool railI = (rawI <= 3u) || (rawI >= PWR_ADC_OVERRANGE_RAW);
  const bool overV = voltageOverRange(rawV, PWR_ADC_OVERRANGE_RAW);
  s_sample.voltageOverRange = overV;
  s_sample.currentOverRange = railI;

  const float pinV = pinVoltFromRaw(rawV, PWR_ADC_VREF, PWR_ADC_FULL_SCALE);
  const float volts = pinV * s_voltRatio;
  const float pinI = pinVoltFromRaw(rawI, PWR_ADC_VREF, PWR_ADC_FULL_SCALE);
  const float amps = currentFromPinVolt(pinI, s_currZeroVolt, s_currVoltPerAmp, PWR_CURR_RANGE_A);

  // 电压有效 = 未落轨、**未超量程**、在 3S 合理窗（6…15V）；>15V（含 26V 经分压 3.39V）一律无效。
  const bool voltValid = (!railV) && (!overV) && (volts >= PWR_VOLT_MIN_VALID) && (volts <= PWR_VOLT_MAX_VALID);
  const bool currValid = (!railI);

  if (voltValid && currValid) {
    if (!s_haveGood) {
      s_voltFilt = volts;   // 首样本直接置入，避免从 0 爬升误判欠压
      s_currFilt = amps;
      s_haveGood = true;
    } else {
      const float alpha = 0.25f;   // 100Hz 下 τ≈40ms
      s_voltFilt += alpha * (volts - s_voltFilt);
      s_currFilt += alpha * (amps - s_currFilt);
    }
    s_goodSamples = nextGoodStreak(s_goodSamples, true);
    s_lastGoodUs = nowUs;
    s_sample.voltage = s_voltFilt;
    s_sample.current = s_currFilt;
  } else {
    // 无效样本：连续计数清零；滤波值保持上一有效值（不参与控制，仅显示）
    s_goodSamples = nextGoodStreak(s_goodSamples, false);
    s_sample.voltage = s_voltFilt;
    s_sample.current = s_currFilt;
  }
  s_sample.voltageValid = voltValid;
  s_sample.currentValid = currValid;
  updateFault(voltValid, currValid, volts, amps);
}

Sample sample() {
  return s_sample;
}

PowerFault fault() {
  return s_fault;
}

bool selfCheck() {
  if (!s_ready) return false;
  SampleHealth h = {};
  h.voltageValid = s_sample.voltageValid;
  h.currentValid = s_sample.currentValid;
  h.consecutiveGoodSamples = s_goodSamples;
  h.lastGoodSampleAgeUs = lastGoodSampleAgeUs();
  h.overCurrentActive = (s_overCurrentCount > 0u);
  h.underVoltageActive = (s_underVoltCount > 0u);
  if (!sampleHealthy(h, PWR_GOOD_SAMPLES_FOR_CHECK, BATCH3_SAMPLE_FRESH_US)) return false;
  return s_fault == POWER_FAULT_NONE;
}

// ---------------- 校准命令 ----------------
// knownReferenceCalibrateCurrent —— 已知参考电流标定（外部电流表读数 → 反算零点）。
// 边界（Codex 复核项 3）：|Iref| < 0.05A 拒绝（ED 下仍有 MCU/Jetson/TPS 待机电流流过 R32，
//   "ED=零电流"是假零）；rail/异常 raw 丢弃；有效样本 < 75% 拒绝。
bool knownReferenceCalibrateCurrent(float irefAmps, float * outZeroVolt) {
  if (!s_ready) return false;
  if (!(irefAmps >= -PWR_CAL_MAX_REF_A && irefAmps <= PWR_CAL_MAX_REF_A)) return false;
  if (irefAmps > -0.05f && irefAmps < 0.05f) return false;   // 拒绝"假零"标定
  uint32_t sum = 0;
  uint16_t okCount = 0;
  for (uint16_t i = 0; i < PWR_CAL_SAMPLES; ++i) {
    uint16_t raw = 0;
    if (!readChannel(ADC_CHANNEL_5, raw)) continue;
    if (raw < 20u || raw >= PWR_ADC_OVERRANGE_RAW) continue;   // 落轨/饱和的样本不参与
    sum += raw;
    okCount++;
  }
  if (okCount < (uint16_t)((uint32_t) PWR_CAL_SAMPLES * 3u / 4u)) return false;
  const float pinAvg = pinVoltFromRaw((uint16_t)(sum / okCount), PWR_ADC_VREF, PWR_ADC_FULL_SCALE);
  const float zero = pinAvg - irefAmps * s_currVoltPerAmp;
  if (!isfinite(zero)) return false;
  if (!(zero >= 1.0f && zero <= 2.3f)) return false;   // 零点必须落在 INA REF ±0.65V 内，否则接线/增益错
  s_currZeroVolt = zero;
  s_calibrated = true;
  if (outZeroVolt != nullptr) *outZeroVolt = zero;
  return true;
}

bool setCurrentGain(float voltsPerAmp) {
  if (!(voltsPerAmp >= 0.05f && voltsPerAmp <= 0.5f)) return false;
  s_currVoltPerAmp = voltsPerAmp;
  s_calibrated = true;
  return true;
}

bool setVoltageRatio(float ratio) {
  // batch3.1：分压比 7.6666667；只允许 7.0…8.5（旧 6.0 会被拒，防止把旧硬件值套到新板）
  if (!(ratio >= PWR_VOLT_RATIO_MIN && ratio <= PWR_VOLT_RATIO_MAX)) return false;
  s_voltRatio = ratio;
  s_calibrated = true;
  return true;
}

void resetCalibration() {
  applyCalDefaults();
}

bool calibrationStored() {
  return s_calStored;
}

float currentZeroVolt() {
  return s_currZeroVolt;
}

float currentGainVoltsPerAmp() {
  return s_currVoltPerAmp;
}

float voltageRatio() {
  return s_voltRatio;
}

// ============================================================
// 校准记录（VE 扇区 5 = 0x08020000，128KB）
// 读写统一 CAL_SLOT_COUNT=512（前 16KB）：旧 bug 的第 513 条保存后加载陈旧校准已消除。
// 应用镜像必须 < 0x08020000；用 _sidata/_sdata/_edata 计算镜像结束地址做运行时护栏。
// ============================================================
static constexpr uint32_t CAL_SECTOR_ADDR = 0x08020000u;
static constexpr uint32_t CAL_SECTOR_BYTES = 128u * 1024u;
static_assert(CAL_SLOT_COUNT * CAL_WORDS_PER_RECORD * 4u <= CAL_SECTOR_BYTES,
              "校准槽范围必须落在扇区内");
static_assert(CAL_SLOT_COUNT == 512u, "读写槽范围必须统一为 512（Codex 复核项 1）");

extern "C" uint32_t _sidata;
extern "C" uint32_t _sdata;
extern "C" uint32_t _edata;

static uint32_t appFlashEnd() {
  const uint32_t dataLoad = (uint32_t) & _sidata;
  const uint32_t dataBytes = (uint32_t) & _edata - (uint32_t) & _sdata;
  return dataLoad + dataBytes;
}

static bool calSectorSafe() {
  return appFlashEnd() < CAL_SECTOR_ADDR;
}

static void clearFlashErrors() {
  __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_EOP | FLASH_FLAG_OPERR | FLASH_FLAG_WRPERR |
                         FLASH_FLAG_PGAERR | FLASH_FLAG_PGPERR | FLASH_FLAG_PGSERR);
}

// loadCalibrationRecord —— 与 save 共用 calScanSlots(CAL_SLOT_COUNT)，取 seq 最大且有效记录。
static bool loadCalibrationRecord() {
  if (!calSectorSafe()) return false;
  const uint32_t * words = reinterpret_cast<const uint32_t *>(CAL_SECTOR_ADDR);
  const CalSlotScan scan = calScanSlots(words, CAL_SLOT_COUNT);
  if (!scan.haveSeq || scan.loadSlot < 0) return false;
  const CalRecord & rec = *reinterpret_cast<const CalRecord *>(words + (uint32_t) scan.loadSlot * CAL_WORDS_PER_RECORD);
  s_voltRatio = rec.voltRatio;
  s_currZeroVolt = rec.zeroVolt;
  s_currVoltPerAmp = rec.voltPerAmp;
  return true;
}

static bool programCalWord(uint32_t addr, uint32_t value) {
  volatile uint32_t * p = reinterpret_cast<volatile uint32_t *>(addr);
  if (*p == value) return true;
  if (*p != CAL_ERASED_WORD) return false;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  HAL_FLASH_Unlock();
  clearFlashErrors();
  const HAL_StatusTypeDef st = HAL_FLASH_Program(FLASH_TYPEPROGRAM_WORD, addr, value);
  HAL_FLASH_Lock();
  __set_PRIMASK(primask);
  return st == HAL_OK && *p == value;
}

static bool eraseCalSector() {
  FLASH_EraseInitTypeDef init = {};
  init.TypeErase = FLASH_TYPEERASE_SECTORS;
  init.Sector = FLASH_SECTOR_5;
  init.NbSectors = 1;
  init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
  uint32_t badSector = 0xFFFFFFFFu;
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  HAL_FLASH_Unlock();
  clearFlashErrors();
  const HAL_StatusTypeDef st = HAL_FLASHEx_Erase(&init, &badSector);
  HAL_FLASH_Lock();
  __set_PRIMASK(primask);
  return st == HAL_OK && badSector == 0xFFFFFFFFu;
}

bool saveCalibration() {
  if (!calSectorSafe()) return false;
  const uint32_t * words = reinterpret_cast<const uint32_t *>(CAL_SECTOR_ADDR);
  CalSlotScan scan = calScanSlots(words, CAL_SLOT_COUNT);
  uint32_t slot = (scan.freeSlot >= 0) ? (uint32_t) scan.freeSlot : CAL_SLOT_COUNT;
  if (slot >= CAL_SLOT_COUNT) {
    // 512 槽全满 → 擦扇区后从 slot0 重写（永不写到 CAL_SLOT_COUNT 之外）
    if (!eraseCalSector()) return false;
    slot = 0;
  }
  CalRecord rec = {};
  rec.magic = CAL_MAGIC;
  rec.version = CAL_VERSION;
  rec.words = (uint16_t) CAL_WORDS_PER_RECORD;
  rec.seq = scan.haveSeq ? (scan.maxSeq + 1u) : 1u;
  rec.voltRatio = s_voltRatio;
  rec.zeroVolt = s_currZeroVolt;
  rec.voltPerAmp = s_currVoltPerAmp;
  rec.crc = calCrc32(reinterpret_cast<const uint8_t *>(&rec), sizeof(CalRecord) - 4u);

  const uint32_t base = CAL_SECTOR_ADDR + slot * sizeof(CalRecord);
  const uint32_t * src = reinterpret_cast<const uint32_t *>(&rec);
  for (uint32_t k = 0; k < CAL_WORDS_PER_RECORD; ++k) {
    if (!programCalWord(base + k * 4u, src[k])) return false;
  }
  const CalRecord & check = *reinterpret_cast<const CalRecord *>(base);
  if (!calRecordValid(check)) return false;
  s_calStored = true;
  s_calibrated = true;
  return true;
}

#else  // !STM32F4xx —— 仅用于链接符号完整（本模块只在 STM32F4 上编译）

void begin() {
}
void poll() {
}
Sample sample() {
  Sample s = {0.0f, 0.0f, 0, 0, false, false, false, false, false};
  return s;
}
PowerFault fault() {
  return POWER_FAULT_NONE;
}
bool selfCheck() {
  return false;
}
bool knownReferenceCalibrateCurrent(float, float *) {
  return false;
}
bool setCurrentGain(float) {
  return false;
}
bool setVoltageRatio(float) {
  return false;
}
bool saveCalibration() {
  return false;
}
void resetCalibration() {
}
bool calibrationStored() {
  return false;
}
float currentZeroVolt() {
  return 1.650f;
}
float currentGainVoltsPerAmp() {
  return 0.200f;
}
float voltageRatio() {
  return 7.6666667f;
}
uint32_t lastGoodSampleAgeUs() {
  return 0xFFFFFFFFu;
}
float voltageFromRaw(uint16_t) {
  return 0.0f;
}
float currentFromRaw(uint16_t) {
  return 0.0f;
}

#endif  // PWR_SENSE_HAS_HAL

}  // namespace power

#endif  // BATCH3_BOARD
