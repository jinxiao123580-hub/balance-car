#pragma once
// ============================================================
// control/encoder_watch.h — 编码器无脉冲判据（纯函数，主机可测）
//
// 依据：batch3_1/encoder_levels/ENCODER_LEVEL_CONTRACT.md §3.4：
//   "增加编码器断线/无脉冲判据（浮空时读数无效），不把浮空当有效计数。"
// 判据：在给定窗口内计数完全不变，且电机命令幅度达到阈值（有命令却没脉冲）⇒ 判无脉冲/缺失。
// 边界：仅诊断用——浮空脚可能拾取噪声产生假计数，不能把"未触发"当作编码器正常的证明；
//       也不改变 PID_STEP 的固定反馈选择（不参与控制）。
// ============================================================
#include <cstdint>

namespace control {

// encoderNoPulse — 是否判"无脉冲/编码器缺失"。
// 参数: countChanged=窗口内计数是否变化；sinceChangeMs=距上次计数变化的时间(ms)；
//       commandHz=当前 STEP 命令(Hz，可负)；minCmdHz=认为"有命令"的最小幅值；minMs=确认窗口(ms)。
// 返回: true = 有命令且窗口内计数不变（疑似编码器缺失）。
inline bool encoderNoPulse(bool countChanged, uint32_t sinceChangeMs, float commandHz,
                           float minCmdHz, uint32_t minMs) {
  if (countChanged) return false;
  const bool commanded = (commandHz >= minCmdHz) || (commandHz <= -minCmdHz);
  if (!commanded) return false;
  return sinceChangeMs >= minMs;
}

// A continuously commanded window; idle time is not evidence of a fault.
struct EncoderWatchState {
  bool active = false;
  int32_t lastCount = 0;
  uint32_t sinceMs = 0;
  bool noPulse = false;
};
inline bool updateEncoderWatch(EncoderWatchState &s, uint32_t nowMs, int32_t count,
                               float commandHz, float minCmdHz, uint32_t minMs) {
  const bool commanded = commandHz >= minCmdHz || commandHz <= -minCmdHz;
  if (!commanded) {
    s.active = false;
    s.lastCount = count;
    s.sinceMs = nowMs;
    s.noPulse = false;
    return false;
  }
  if (!s.active || count != s.lastCount) {
    s.active = true;
    s.lastCount = count;
    s.sinceMs = nowMs;
    s.noPulse = false;
    return false;
  }
  s.noPulse = encoderNoPulse(false, (uint32_t)(nowMs - s.sinceMs), commandHz, minCmdHz, minMs);
  return s.noPulse;
}

}  // namespace control
