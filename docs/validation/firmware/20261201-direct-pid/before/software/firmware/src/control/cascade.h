#pragma once
// ============================================================
// control/cascade.{h,cpp} — 串级速度环：速度 PI → speedAngleCorrection；
// 外环权限 → targetBalanceAngle。
//
// control 不得 include remote/：远控叠加量由 main 以参数/数据接口传入。
// ============================================================
#include <Arduino.h>

#include "core/cfg.h"
#include "core/state.h"
#include "core/util.h"

namespace control {

// 运动控制 v2 总开关（2026-11-20）：positionKp(X) > 0.0001f → 位置斜坡+位置环+速度 PI；
// 否则回退 2026-11-20 之前的旧路径（targetForwardSpeed = speedCmd）。运行时切换，不用重烧。
// 读：outerLoop（分支）、mixMotors（MIN_HZ 是否生效）、remote 驻车 hold（v2 时禁用）。
bool positionLoopActive();

// speedMeasTauS：速度测量一阶低通时间常数（运行时可变）｜ 单位 s ｜ 0=禁用（直接透传）｜
//   初值 = core/cfg.h 的 SPEED_MEAS_TAU_S(0.05)；写：panel `Q <秒>` 命令（clamp 0.02~1.0）｜
//   读：outerLoop 每 100Hz 按 alpha=dt/(tau+dt) 现算（改 tau 下一拍立即生效）｜ 不持久化。
extern float speedMeasTauS;

// outerLoop：100Hz 串级外环（无返回）。
// v2（X>0.0001）：speedCmd → 位置斜坡 rampTargetCount → 位置环(trim=X*posErr, ±Y)
//   → 剩余距离制动包络 → velCmd = speedCmd + trim（前馈）→ clamp ±MS → 速度 PI(K/I/D) → N 限幅。
// 速度环输入统一用测量低通后的 vehicleSpeedFiltered（task-13，tau=speedMeasTauS），raw vehicleSpeed 只进遥测。
// X=0（旧路径）：velCmd = targetForwardSpeed（= speedCmd，或 remote 位置保持/运动计划给出的值）。
// 参数：jogPositionControl/jogAngleControl=远控点动调度标志；motionWasBusy=^ 运动接管标志（真则清 SP）；
//   manualPitchBusy=手动俯仰忙；jogLeanOffset=jog 倾角 deg。
// SP 链路超时看护（2026-11-25，R2 硬前置）：本函数开头 100Hz 检查
//   (millis()-lastSpeedCmdMs)>=SP_CMD_TIMEOUT_MS 且 speedCmd!=0 → speedCmd=0 + clearMotionIntegrator()
//   （时间戳由 panel SP 命令刷新；只累计 spTimeoutCount，不主动发 BLE）。
// 调用：main.cpp 每 4 个 400Hz 拍一次（100Hz），在 remote::tick100() 之后。
// 输出：positionSpeedTarget/targetForwardSpeed/速度误差/各项贡献/N 限幅量/speedAngleCorrection。
void outerLoop(bool jogPositionControl, bool jogAngleControl, bool motionWasBusy,
               bool manualPitchBusy, float jogLeanOffset);

// 400Hz 外环权限 + 目标角（原 updateOuterLoopAuthority）。
// normalAuthority / leanOffset 来自 remote::normalAuthority() / remote::leanOffset()。
// updateAuthority：400Hz 外环权限与目标角合成。参数 normalAuthority=手动俯仰正常权限 0~1、leanOffset=远控倾角 deg。
//   无返回 ｜ 调用：main.cpp loop 每拍 400Hz ｜ 输出 outerLoopAuthority 与 targetBalanceAngle。
//   边界：|pitch-O|>=OUTER_DISABLE_ANGLE_DEG 时权限 0、目标角回到 O；权限<0.2 时积分按 0.95/拍释放。
void updateAuthority(float normalAuthority, float leanOffset);

// ^ 运动驱动接管时清零速度环历史（原 updateOuterLoop 运动分支里的 3 行清零）。
// clearSpeedLoopForMotionBypass：^ 运动驱动接管时清零速度环历史（无参/无返回）｜
//   调用：remote::motionDriveTick（100Hz 入口）｜ 清误差/积分/各贡献/修正角，避免接管瞬间跳变。
void clearSpeedLoopForMotionBypass();

// 故障/保护路径（IMU 失效 / 倒地 / 掉拍）清运动积分与位置参考（无参/无返回）。
// clearMotionIntegrator：速度积分清零 + 位置斜坡目标锁到当前实际位置 vehiclePosition。
//   调用：control::clearOutputDiagnostics()（三条保护路径共用）｜ 事件触发。
void clearMotionIntegrator();

}  // namespace control
