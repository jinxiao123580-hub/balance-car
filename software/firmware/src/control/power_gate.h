#pragma once
// ============================================================
// control/power_gate.h — 采样健康/恢复闸门的纯逻辑（无 Arduino/HAL 依赖，可在主机单元测试）
//
// 背景（Codex 复核项 2/6）：
//   * 旧实现 selfCheck 只数"曾经好过 3 个样本"，转换失败不清计数、也不查电流有效性/新鲜度
//     → 电流掉线或陈旧读数也可能放行使能；
//   * ER 恢复只查 imuFailCount/电压/倾角，缺"静止 + 姿态有限且新鲜 + 清运动目标"，
//     NaN 姿态下 fabs(NaN)>阈值 为 false 也会放行。
// 本文件把判据收敛为两个纯函数，power_sense/main/cmd 共用；主机测试逐项注入。
// ============================================================
#include <cstdint>

namespace power {

// nextGoodStreak — "连续有效样本"计数更新：任何非好样本立即归零，好样本+1（上限 1000）。
// 采样调用链在转换失败/任一通道无效时都必须走这里，禁止出现"曾经好过"的陈旧计数（Codex 复核项 2）。
inline uint16_t nextGoodStreak(uint16_t prev, bool good) {
  if (!good) return 0u;
  return (prev < 1000u) ? (uint16_t)(prev + 1u) : prev;
}

// SampleHealth — 当前采样链健康输入（由 power_sense 维护）。
struct SampleHealth {
  bool voltageValid;               // 本样本电压有效（非轨、非超量程、在有效窗内）
  bool currentValid;               // 本样本电流有效（非轨）
  uint16_t consecutiveGoodSamples; // **连续**同时 V/I 有效的样本数（任何失败立即归零）
  uint32_t lastGoodSampleAgeUs;    // now - 最近一次有效样本时刻（us）；无样本时取大值
  bool overCurrentActive;          // 过流条件当前成立（未去抖也算，宁可更严）
  bool underVoltageActive;         // 欠压条件当前成立
};

// sampleHealthy — 采样链是否可被当作"可信且新鲜"，用于自检/ER 放行。
// 参数: minGoodSamples=至少连续有效样本数（3）；maxAgeUs=最近有效样本最大年龄（100000us=100ms）。
// 边界: 任一通道无效 / 连续数不足 / 陈旧 / 过流或欠压条件成立 → false（禁止用陈旧健康读数使能）。
inline bool sampleHealthy(const SampleHealth & s, uint16_t minGoodSamples, uint32_t maxAgeUs) {
  if (!s.voltageValid || !s.currentValid) return false;
  if (s.consecutiveGoodSamples < minGoodSamples) return false;
  if (s.lastGoodSampleAgeUs > maxAgeUs) return false;
  if (s.overCurrentActive || s.underVoltageActive) return false;
  return true;
}

// RecoveryInputs — ER 显式恢复的输入（Codex 复核项 6）。
struct RecoveryInputs {
  bool imuOk;                  // imuFailCount == 0
  bool attitudeFinite;         // pitch 是有限数（NaN/Inf 直接拒）
  bool attitudeFresh;          // IMU 最近成功读取足够新（无故障且未掉拍）
  bool stationary;             // |vehicleSpeed| 小且无运动/jog 通路活跃
  bool sampleHealthy;          // sampleHealthy(...) 通过
  bool movementTargetsCleared; // speedCmd/targetForwardSpeed/积分已清（防 ER 后旧运动续跑）
};

// recoveryAllowed — ER 是否允许清锁存并重新使能。全条件同时成立才 true。
inline bool recoveryAllowed(const RecoveryInputs & in) {
  return in.imuOk && in.attitudeFinite && in.attitudeFresh && in.stationary &&
         in.sampleHealthy && in.movementTargetsCleared;
}

}  // namespace power
