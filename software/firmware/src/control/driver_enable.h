#pragma once
// ============================================================
// control/driver_enable.{h,cpp} —— batch3 驱动使能（EN）控制与故障锁存
//
// 硬件（`batch3/EN_HW_CONTRACT.md`，已落 SCH）：
//   PE2 → R34 10k → Q2(MMBT3904) B；PE3 → R36 10k → Q3 B；E=GND，C=模块 ENN；
//   模块 R2 20k 把 ENN 上拉到 VIO=+3V3；Q 基极另有 10k 下拉到 GND。
//   极性：GPIO **高 = 使能**（ENN 拉低）；GPIO 低/高阻 = **禁能**。
//   复位/上电 GPIO 高阻 ⇒ 硬件默认禁能，不依赖固件先跑。
//
// 分层：
//   driver_logic.h（纯状态机，主机可测）← 本模块只做 GPIOE 映射 + 顺序封装。
//   **顺序契约（Codex 复核项 4）**：故障路径统一调用 driverFaultStop()，内部严格
//   driverFaultTrip()（先拉低 EN）→ control::stopBothMotors()（再停 STEP），main 不再手写顺序。
//   重复故障不产生新的 changed（防 400Hz 刷屏）。
// ============================================================
#include <Arduino.h>

#include "core/cfg.h"
#include "control/driver_logic.h"

namespace control {

// DriverFault —— 故障码（锁存后由 PB 命令/`!` 诊断回读；数值稳定，勿随意改）。
enum DriverFault : uint8_t {
  DRIVER_FAULT_NONE = 0,
  DRIVER_FAULT_IMU_COMM = 1,             // BMI270 I2C 连续读失败（≥IMU_FAIL_CONFIRM_COUNT）
  DRIVER_FAULT_OVERCURRENT = 2,          // PA5 连续超 ±PWR_CURR_TRIP_A
  DRIVER_FAULT_UNDERVOLTAGE = 3,         // PA4 连续低于 PWR_VOLT_TRIP_V
  DRIVER_FAULT_POWER_SENSE_INVALID = 4,  // 采样无效/超量程/落轨连续确认（断线/分压坏）
  DRIVER_FAULT_FALL = 5,                 // 倒地保护触发
  DRIVER_FAULT_MANUAL = 6,               // 面板 ED 显式禁能
  DRIVER_FAULT_UNKNOWN = 7,
};

// driverEnableInit —— setup() 第一条：开 GPIOE 时钟、PE2/PE3 推挽输出、写低（禁能），复位锁存。
// 调用者: main.cpp setup() 最前面（早于 initMotors）。BATCH3_BOARD=0 时为空函数。
void driverEnableInit();

// driverEnableSet —— 请求使能/禁能（禁能总是允许；锁存/未初始化时拒绝使能）。返回实际生效态。
bool driverEnableSet(bool on);

// driverEnableActive —— 当前是否使能（GPIO 高且无锁存）。
bool driverEnableActive();

// driverFaultLatched —— 是否有未清除的故障锁存。
bool driverFaultLatched();

// driverFaultCode —— 当前/最近故障码（清除后归 NONE）。
DriverFault driverFaultCode();

// driverFaultTrip —— 只做"拉低 EN + 置锁存"（硬件关断）；STEP 停止由 driverFaultStop 负责。
void driverFaultTrip(DriverFault code);

// driverFaultStop —— 故障停机统一入口：**先** driverFaultTrip（EN 拉低），**再** stopBothMotors。
// 调用者: main.cpp 的 IMU/电源/倒地故障分支、cmd.cpp 的 ED。重复调用无副作用、不刷屏。
void driverFaultStop(DriverFault code);

// driverFaultClear —— 显式恢复：只清锁存（不自动使能，调用方随后 driverEnableSet(true)）。
bool driverFaultClear();

// driverFaultName —— 故障码短名（静态字符串）。
const char * driverFaultName(DriverFault code);

// driverEnableStateChanged —— 状态跳变一次性标志（读后自清；用于故障/恢复日志只打一次）。
bool driverEnableStateChanged();

}  // namespace control
