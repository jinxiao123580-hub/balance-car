// ============================================================
// control/driver_enable.cpp —— batch3 驱动使能（EN）落地
// 纯状态机在 driver_logic.h（主机可测）；本文件只做 GPIOE 映射与"先 EN 后 STEP"封装。
// ============================================================
#include "control/driver_enable.h"

#ifdef STM32F4xx
#include <stm32f4xx_hal.h>
#endif

#include "control/motor.h"   // driverFaultStop() 需要 control::stopBothMotors()

namespace control {

#if BATCH3_BOARD

// 纯状态机实例（定义见 driver_logic.h）
static DriverLogic s_logic = {false, false, false, 0u, false};

// writeEnablePins —— 把两路 EN 脚写成给定电平（true=高=使能；false=低=禁能）。
// 直接写 BSRR：无读-改-写窗口；PE2=bit2、PE3=bit3。
static inline void writeEnablePins(bool on) {
  const uint32_t setBits = (1UL << 2) | (1UL << 3);  // PE2 | PE3
  if (on) {
    GPIOE->BSRR = setBits;                 // 置高 = 使能
  } else {
    GPIOE->BSRR = setBits << 16;           // 置低 = 禁能
  }
}

void driverEnableInit() {
  // GPIOE 时钟必须先开：本函数在 setup() 最前面、任何 pinMode(GPIOE 脚) 之前运行，
  // Arduino 内核不会预先打开 GPIOE 时钟；不开时钟的话下面所有 BSRR/MODER 写都无效。
#ifdef STM32F4xx
  __HAL_RCC_GPIOE_CLK_ENABLE();
#endif
  // 先把输出寄存器写成低，再切输出模式（避免切模式瞬间输出旧值）。
  GPIOE->BSRR = ((1UL << 2) | (1UL << 3)) << 16;              // ODR = 0（禁能）
  GPIOE->OTYPER &= ~((1UL << 2) | (1UL << 3));                // 推挽
  GPIOE->OSPEEDR &= ~((3UL << (2u * 2u)) | (3UL << (3u * 2u)));  // 低速
  GPIOE->PUPDR &= ~((3UL << (2u * 2u)) | (3UL << (3u * 2u)));    // 无上下拉
  GPIOE->MODER &= ~((3UL << (2u * 2u)) | (3UL << (3u * 2u)));    // 先清
  GPIOE->MODER |= ((1UL << (2u * 2u)) | (1UL << (3u * 2u)));     // 再置 01=输出
  writeEnablePins(false);
  driverLogicInit(s_logic);
}

bool driverEnableSet(bool on) {
  const bool ok = driverLogicSetEnable(s_logic, on);
  if (ok) writeEnablePins(on);
  return ok;
}

bool driverEnableActive() {
  return s_logic.initialized && s_logic.active && !s_logic.latched;
}

bool driverFaultLatched() {
  return s_logic.latched;
}

DriverFault driverFaultCode() {
  return (DriverFault) s_logic.fault;
}

void driverFaultTrip(DriverFault code) {
  // 铁律：先断硬件（EN 拉低），再由调用方/driverFaultStop 停 STEP。
  driverLogicTrip(s_logic, (uint8_t) code);
  writeEnablePins(false);   // 幂等：即使状态机判定无变化也确保硬件是禁能
}

void driverFaultStop(DriverFault code) {
  // **顺序契约**：EN 先断（硬件关断功率级），STEP 后停。任何故障路径只允许走这里。
  driverFaultTrip(code);
  control::stopBothMotors();
}

bool driverFaultClear() {
  const bool changed = driverLogicClear(s_logic);
  if (changed) writeEnablePins(false);
  return s_logic.initialized;
}

const char * driverFaultName(DriverFault code) {
  switch (code) {
    case DRIVER_FAULT_NONE: return "none";
    case DRIVER_FAULT_IMU_COMM: return "imu_comm";
    case DRIVER_FAULT_OVERCURRENT: return "overcurrent";
    case DRIVER_FAULT_UNDERVOLTAGE: return "undervoltage";
    case DRIVER_FAULT_POWER_SENSE_INVALID: return "sense_invalid";
    case DRIVER_FAULT_FALL: return "fall";
    case DRIVER_FAULT_MANUAL: return "manual";
    default: return "unknown";
  }
}

bool driverEnableStateChanged() {
  return driverLogicTakeChanged(s_logic);
}

#endif  // BATCH3_BOARD

}  // namespace control
