#pragma once
// ============================================================
// control/driver_logic.h — 驱动使能/故障锁存状态机的纯逻辑（无 Arduino/HAL 依赖，可在主机测试）
//
// 背景（Codex 复核项 4）：旧实现每次 driverFaultTrip() 都把 changed 置 true，main 的故障分支会
// 每 400Hz 反复直写 FAULT 日志；且"EN 先断、STEP 后停"只是调用顺序约定，没有可测的封装。
// 现在：状态机纯逻辑可注入测试（重复故障不产生新 changed、首因保留、锁存期间拒绝使能）；
// driver_enable.cpp 只做 GPIO 映射；main 统一调用 driverFaultStop()（内部顺序 = trip→stop）。
// ============================================================
#include <cstdint>

namespace control {

// DriverLogic — 纯状态（fault 用 uint8_t，编码见 driver_enable.h 的 DriverFault）。
struct DriverLogic {
  bool initialized;  // driverEnableInit 已执行
  bool active;       // EN 当前为高（使能）
  bool latched;      // 故障锁存
  uint8_t fault;     // 故障码（锁存期间保留**首个**故障码）
  bool changed;      // 自上次 takeChanged 后是否发生可观测变化（active/latched/fault）
};

// driverLogicInit — 复位到"未初始化、禁能、无锁存"，并置 changed（供上电日志一次）。
inline void driverLogicInit(DriverLogic & s) {
  s.initialized = true;
  s.active = false;
  s.latched = false;
  s.fault = 0u;
  s.changed = true;
}

// driverLogicSetEnable — 请求使能/禁能。禁能总是允许；使能在未初始化/锁存时被拒绝。
// 返回: 实际是否处于使能态（与硬件写后的状态一致）。
inline bool driverLogicSetEnable(DriverLogic & s, bool on) {
  if (!on) {
    if (s.active) s.changed = true;
    s.active = false;
    return true;
  }
  if (!s.initialized || s.latched) return false;
  if (!s.active) s.changed = true;
  s.active = true;
  return true;
}

// driverLogicTrip — 故障入口：拉低使能 + 置锁存；重复同码故障**不**再置 changed（防刷屏）。
// 返回: true = 本次调用造成状态变化（active/latched/fault 之一变了）。
inline bool driverLogicTrip(DriverLogic & s, uint8_t code) {
  bool changedNow = false;
  if (s.active) {
    s.active = false;
    changedNow = true;
  }
  if (code != 0u && !s.latched) {
    s.fault = code;       // 保留第一个故障码（首因更接近根因）
    s.latched = true;
    changedNow = true;
  } else if (code != 0u) {
    s.latched = true;     // 已锁存：不覆盖首个故障码
  }
  if (changedNow) s.changed = true;
  return changedNow;
}

// driverLogicClear — 显式恢复：只清锁存/故障码，不动 active（调用方随后显式使能）。
// 返回: true = 确有可清状态（changed 置位）；false = 本来就没锁存（无变化）。
inline bool driverLogicClear(DriverLogic & s) {
  if (!s.latched && s.fault == 0u) return false;
  s.latched = false;
  s.fault = 0u;
  s.changed = true;
  return true;
}

// driverLogicTakeChanged — 读后自清：调用方只在跳变时打印/回显（非阻塞、不刷屏）。
inline bool driverLogicTakeChanged(DriverLogic & s) {
  const bool c = s.changed;
  s.changed = false;
  return c;
}

}  // namespace control
