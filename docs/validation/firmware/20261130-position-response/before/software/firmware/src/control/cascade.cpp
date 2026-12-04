#include "control/cascade.h"

// ============================================================
// 全局状态定义（core/state.h 的 extern 在此落地，必须在全局作用域）
// ============================================================
// ------------------------------------------------------------
// 速度P直接STEP快速阻尼
//
// 用于解决“只改变目标角度，轮速响应滞后明显”的问题。
// 这一路直接叠加到直立环STEP频率输出，但权限受姿态限制。
// ------------------------------------------------------------
// speedLoopDirection：速度修正→目标角的符号 ｜ 无量纲 ±1 ｜ 当前 -1（2026-09-02 架空实测定反后翻号）｜
//   写：无（编译期常量）｜ 读：outerLoop、remote 点动方向 ｜ 100Hz。
//   **2026-11-23 实测更正**：-1 是"速度修正→目标角"这一层的极性约定，与 lean/点动方向映射共用，
//   **不要用改它来翻速度环方向**。内部速度指令与 vehicleSpeed/vehiclePosition 统一"向前=正"：
//   dir=-1 时 err>0（需要前进）→ P>0 → ×(-1) → 目标角低于 O → 前进；所以 **speedKp 必须为正**才是负反馈。
//   旧默认 K=-0.10 叠加 dir=-1 = 双重取负 = 正反馈（实测静置 20s：摆 139mm、漂移 +7.69mm/s、Δ 46.7° 触发保护）。
//   （注：上面“速度P直接STEP快速阻尼/叠加到直立环STEP频率输出”是已删除的 speedDirect 通道，
//    现在速度环只改目标倾角，不再直接叠加 STEP 频率。）
// speedLoopDirection：由 BODY_FORWARD_SIGN 推导（task-15 符号单点定义，禁止写死 ±1）。
//   推导依据：plant 为"corr>0 ⇒ +内部速度方向加速"时，负反馈要求 dir 与 plant 同号；
//   当前 BODY_FORWARD_SIGN=-1 ⇒ speedLoopDirection=-1（与 2026-09-02 架空实测及 11-23 稳定实测一致）。
int speedLoopDirection = BODY_FORWARD_SIGN > 0.0f ? 1 : - 1;
// 经典速度PI外环（改目标角）：speedAngleCorrection 叠加到目标平衡角，让车倾斜以移动。
// **闪存里已有 SAVE 记录时以下默认值不生效**（开机 paramsBoot 会用记录覆盖 RAM）；
//   影响面仅：新刷固件 / 擦除 flash / 发 DEF 命令。
// speedKp：速度环 P 增益（面板 K / SV 命令在线可调）｜ 单位 deg/(count/50ms) ｜ 默认 +0.10。
//   **极性（2026-11-23 实车修正）**：内部速度指令与 vehicleSpeed/vehiclePosition 统一"向前=正"，
//   而 P 之后还要乘 speedLoopDirection(-1)，所以 **K 必须为正**才是负反馈（K<0 = 双重取负 = 正反馈）。
//   实测（O=1.10，静置 20s）：K=+0.10 摆 7.2~8.0mm、漂移 +0.01mm/s（两次复现，最优）；
//   K=+0.20 摆 7.6mm/漂移 +0.26mm/s；K=+0.05 摆 32.7mm；K=0 摆 10.2mm；K=-0.10 摆 139mm/漂移 +7.69mm/s/Δ 46.7° 触发保护。
//   幅值依据：|K|=0.02 太小（SP=8 只给 0.16°，低于静摩擦破粘 0.5~0.7°）；|K|=0.10 在 SP±8 给 ±43mm 对称位移。
//   写：panel K/SV/LOAD/DEF ｜ 读：outerLoop 100Hz。
float speedKp = 0.10f;  // 2026-11-23 极性修正：正值=负反馈（旧默认 -0.10 是正反馈，实车已复现失稳）。
// 2026-11-19（旧链路 K=-0.10，方向由"SP 不取反"抵消，位移结论仍可用）：|K|=0.02 太小（SP=8 只给 0.16°），
//   |K|=0.10 在 SP±8 给 +43.8/−43.0mm 对称位移（2% 差）；|K|≥0.20 猛冲（SV 0.20/0.30 实测 −47.9/−11.9mm/s）。
//   注意：以上只说明"幅值"，符号结论已作废 —— 正确极性是 K>0（见上）。
// speedKi：速度环 I 增益（面板 I）｜ 单位 deg/((count/50ms)·s) ｜ 默认 0（暂关；符号约定见下）｜
//   写：panel I/LOAD/DEF ｜ 读：outerLoop（条件积分+抗饱和）｜ 100Hz。
float speedKi = 0.0f;  // 暂关。**I 必须与 K 同号 = 正**（当前 K=+0.10，所以启用时 I 应为正）。
//   原因：P/I/D 三项相加后整体乘 speedLoopDirection(-1)；只有 I 与 K 同号，积分项才与 P 同向。
//   量级：≈ K/τ（τ=1~3s → I≈+0.03~+0.10）。
//   历史：2026-11-19 试过"加 I 变极限环/稳态反向"，那次用 I=+0.01/+0.02 配 K=-0.10（两者反号）——
//   失败是符号问题，不是 I 本身不行（2026-11-23 已确认正确极性为 K>0，I 应为正）。
// speedKd：速度环 D 增益（面板 E）｜ 单位 deg·s/(count/50ms) ｜ 默认 0 ｜ 写：panel E/LOAD/DEF ｜ 读：outerLoop ｜ 100Hz。
//   注意不要与直立环 balanceKd 混淆：本值作用在 speedErrorDotFilt 上，单位差一个时间量纲。
float speedKd = 0.0f;
// MAX_SPEED_ANGLE（N）：速度修正目标角硬限幅 ｜ 单位 deg ｜ 默认 0.8（Phase A 回保守基线）：
//   N=2.0 时速度误差一大外环就反向拽 2° 翻车；0.8 起步 0.96° 截到 0.8°（仍破粘）、反向最大 0.8° 拽不翻。
//   写：panel N/LOAD/DEF ｜ 读：outerLoop 钳位、面板回显 ｜ 100Hz。
//   饱和点：|speedAngleUnclamped|>=N 即饱和；|K|=0.10 时对应 |speedError|>=N/|K|=8 count/50ms（≈14.8mm/s）。
float MAX_SPEED_ANGLE = 0.8f;  // Phase A 回保守基线（0.8° 是旧结构的稳定边界）。
// SPEED_INTEGRAL_LIMIT（W）：速度积分累积上限 ｜ 单位 (count/50ms)·s（误差×秒）｜ 默认 50 ｜
//   写：panel W/LOAD/DEF ｜ 读：outerLoop 抗饱和候选钳位 ｜ 100Hz。
float SPEED_INTEGRAL_LIMIT = 50.0f;  // 速度PI积分累积上限（误差×秒，非deg）
// ------------------------------------------------------------
// 串级速度PI外环
//
// 控制结构：
//
// targetForwardSpeed
//        ↓
// 速度误差 = target - Kalman融合速度
//        ↓
// 速度直投（P×比例 + 积分Gain）→ 直接叠加STEP Hz（该通道已退出控制，仅历史说明）
//        ↓
// 直立PD（400Hz）
//        ↓
// STEP频率
//
// 速度外环每50ms执行一次 = 20Hz。
// （旧"速度PI→目标倾角→改targetBalanceAngle"路径已移除：见 .bak_deadcode_20260902）
// ------------------------------------------------------------
// （注：上方结构说明里的“速度外环每 50ms 执行一次 = 20Hz”与当前实现不符，以代码为准：
//   main.cpp 每 4 个 400Hz 拍调用一次 outerLoop = 100Hz/10ms；N 限幅仍是 deg，饱和点见 MAX_SPEED_ANGLE 注释。）
// （注：上方“旧速度PI→目标倾角→改 targetBalanceAngle 路径已移除”与当前实现不符：
//   现在 speedAngleCorrection 正是经 updateAuthority() 叠加到 targetBalanceAngle（串级结构已恢复），
//   被删除的是更早的 speedDirect（直接叠 STEP Hz）通道，看代码为准。）
// 很小的速度误差不积分，避免零附近反复积累
// SPEED_ERROR_DEADBAND（J）：速度 P / 积分门控死区 ｜ 单位 count/50ms ｜ 默认 0.5（≈0.93mm/s）｜
//   只有 |speedError|>J 且外环权限>=0.2 才继续累积积分 ｜ 写：panel J/LOAD/DEF ｜ 读：outerLoop ｜ 100Hz。
float SPEED_ERROR_DEADBAND = 0.5f;  // J：原 2.0 的四分之一，同时作用于速度 P 与积分门控。
// 目标速度变化限幅。
// 当前targetForwardSpeed通常为0，这个参数主要为后续遥控前进保留。
// 2026-11-19：8 太小——车被锁在"几 mm/s"的静摩擦主导区间，任何环都稳不住。
// 放到 30，允许进入正常巡航速度（SP 命令仍受此钳制）。
// 2026-11-20: runtime variable + `MS <v>` command (RAM-only), no reflash for range tuning.
// MAX_TARGET_FORWARD_SPEED（MS 命令，RAM-only）：目标速度上限 ｜ 单位 count/50ms ｜ 默认 30（≈55.5mm/s）｜
//   历史：8 太小，车被锁在静摩擦主导的几 mm/s 区间；放到 30 才允许进入正常巡航。
//   写：panel MS 命令（0.5~60 夹紧）、SP 钳位 ｜ 读：outerLoop 安全限幅 ｜ 100Hz。
//   （注：旧注释“当前 targetForwardSpeed 通常为 0，主要为后续遥控前进保留”已过时：SP/MS 已启用。）
float MAX_TARGET_FORWARD_SPEED = 30.0f;
// ============================================================
// 大角度直立优先
//
// 小角度：速度环 + 位置环全部参与
// 中等角度：外环平滑减弱
// 大角度：外环完全退出，只保留直立PD救车
// ============================================================
// OUTER_FULL_ANGLE_DEG（F）：外环全权限角 ｜ 单位 deg（相对机械平衡角 O）｜ 默认 5.0 ｜
//   |pitch-O|<=F 时 outerLoopAuthority=1 ｜ 写：panel F/LOAD/DEF ｜ 读：updateAuthority 400Hz。
float OUTER_FULL_ANGLE_DEG = 5.0f;  // |pitch-平衡点| <= 此角：外环全权限
// OUTER_DISABLE_ANGLE_DEG（G）：外环退出角 ｜ 单位 deg（相对 O）｜ 默认 10.0 ｜
//   |pitch-O|>=G 时 authority=0，只留直立 PD 救车 ｜ 写：panel G/LOAD/DEF ｜ 读：updateAuthority 400Hz。
float OUTER_DISABLE_ANGLE_DEG = 10.0f;  // >=此角：外环退出，只留直立PD
// 直立环衰减的历史参数（已并入外环权限，不再单独存在）。range 0~1。
// 用户方案：削弱直立环(如0.7)给速度环让权重，速度环直接叠加到轮速而非改目标角。
// 外环当前权限：0~1
// outerLoopAuthority：外环权限 0~1 ｜ 无量纲 ｜ 写：updateAuthority（5°~10° 线性插值）400Hz、故障清零 ｜
//   读：outerLoop 积分门控、遥测第8列 ｜ 400Hz 更新 / 100Hz 使用。
float outerLoopAuthority = 1.0f;
// ============================================================
// 目标值
// ============================================================
// targetForwardSpeed：速度环目标速度 ｜ 单位 count/50ms，向前为正（1.85mm/s per count/50ms）｜
//   写：outerLoop（SP/点动）、remote 位置保持/运动计划、故障清零 ｜ 读：outerLoop 算 speedError、遥测 ｜ 100Hz。
float targetForwardSpeed = 0.0f;
// speedCmd：内部目标速度（唯一速度设定入口）｜ 单位 count/50ms ｜ **正=前进**（与 vehicleSpeed/vehiclePosition 同向）｜
//   接口约定：面板 `SP <v>` 的 v>0=后退；SP 处理时取反写入本变量（2026-11-23 极性修正），回显/`?` 再取反显示接口值。
//   与 ^ 手动通路互斥：^ 活动时被清零。范围 ±MAX_TARGET_FORWARD_SPEED ｜
//   写：panel SP 命令（取反）、MS 收缩时回钳、故障清零、SP 链路超时清零、ST 急停清零 ｜ 读：outerLoop ｜ 100Hz。
float speedCmd = 0.0f;
// lastSpeedCmdMs：最近一次收到 SP 命令的 millis() 时刻（SP 超时看护用）｜ 单位 ms ｜ 0=上电后未收到过。
//   写：panel/cmd.cpp 的 SP 分支（每次 SP 刷新，含 SP 0）｜ 读：outerLoop 100Hz 超时判定 ｜
//   判定用无符号差 (uint32_t)(millis()-lastSpeedCmdMs)，兼容 millis() 约 49.7 天回绕。
uint32_t lastSpeedCmdMs = 0;
// spTimeoutCount：SP 链路超时累计次数（只增）｜ 写：outerLoop 超时分支 ｜ 读：`!` 诊断（不主动发 BLE）。
uint32_t spTimeoutCount = 0;
// estopCount：ST 急停累计执行次数（只增）｜ 写：panel ST 命令 ｜ 读：`!` 诊断。
uint32_t estopCount = 0;
// ============================================================
// 目标角阶跃测试
//
// TEST_TARGET_ANGLE_OFFSET:
// 当前关闭阶跃测试：TEST_TARGET_ANGLE_OFFSET = 0.0f
// 速度PI同样关闭。
// 本版只用于观察：
//   1. Kalman pitch
//   2. gyroPitchRate
//
// 用于判断落地运动时：
// 是真实车体仍在持续旋转，还是Kalman角度被动态加速度拉偏。
// ============================================================
// 目标角阶跃诊断已关闭，正式外环版本不再使用固定阶跃。
// ============================================================
// 速度PI控制变量
// ============================================================
// speedError：速度环误差 = targetForwardSpeed - vehicleSpeed ｜ 单位 count/50ms ｜
//   写：outerLoop、故障清零 ｜ 读：outerLoop 的 P/D 与积分门控、遥测第34列 ｜ 100Hz。
float speedError = 0.0f;
// speedPContribution：速度 P 项 = speedKp*speedError ｜ 单位 deg（已含 K 的量纲）｜ 写：outerLoop ｜
//   读：outerLoop 合成、遥测第35列 ｜ 100Hz。
float speedPContribution = 0.0f;
// speedIContribution：速度 I 项 = speedKi*speedIntegral（I 与 K 同号 ⇒ 与 P 同向）｜ 单位 deg ｜ 写：outerLoop ｜
//   读：outerLoop 合成、遥测第36列 ｜ 100Hz。
float speedIContribution = 0.0f;
// speedAngleUnclamped：N 限幅前的目标角修正 = speedLoopDirection*(P+I+D)+jogLeanOffset ｜ 单位 deg。
//   量纲：每一项都是 deg；P=speedKp[deg/(count/50ms)]*err[count/50ms]，D=speedKd[deg·s/(count/50ms)]*dot，
//   jogLeanOffset 是远控点动倾角（deg，不乘方向系数）。写：outerLoop ｜ 读：限幅、遥测第37列 ｜ 100Hz。
float speedAngleUnclamped = 0.0f;
// speedAngleLimited：N 限幅后、slew 前的目标角 ｜ 单位 deg，范围 ±MAX_SPEED_ANGLE(0.8) ｜
//   写：outerLoop ｜ 读：outerLoop slew 计算、遥测第38列 ｜ 100Hz。
float speedAngleLimited = 0.0f;
// 速度直投积分（治"往一边溜"）：对准 speedError 累积、直接叠到 STEP Hz，不进平衡角。
// 只加直投积分不碰速度PI目标角路，前进/转弯(targetForwardSpeed/turnKp)语义保留。
// speedIntegral：速度 I 的积分累积（经典串级，会进目标角）｜ 单位 (count/50ms)·s ｜
//   范围 ±SPEED_INTEGRAL_LIMIT（W=50）｜ 写：outerLoop、故障/运动清零、remote 捕获位置 ｜ 读：outerLoop ｜ 100Hz。
//   （注：上方“速度直投积分…直接叠到 STEP Hz、不进平衡角”是已删除通道的历史说明，以当前代码为准：
//    本积分经 speedIContribution 进入目标角，不再直接叠 STEP。）
float speedIntegral = 0.0f;  // 经典速度PI积分累积（纯串级，会进目标角）
// speedAngleCorrection：速度环输出、实际叠加到目标倾角的修正量（slew 后）｜ 单位 deg ｜
//   写：outerLoop 每 100Hz 朝 speedAngleLimited 最多迈 0.10°；clearSpeedLoopForMotionBypass 清 0 ｜
//   读：updateAuthority 合成 targetBalanceAngle、remote 运动 seed、遥测第7列 ｜ 100Hz。
float speedAngleCorrection = 0.0f;  // 经典速度PI输出的目标倾角修正（叠加到 targetBalanceAngle）
// speedErrorPrev：上一拍速度误差（微分用）｜ 单位 count/50ms ｜ 写：outerLoop、故障清零 ｜ 读：outerLoop ｜ 100Hz。
float speedErrorPrev = 0.0f;  // 速度误差微分阻尼：上一拍误差
// speedErrorDotFilt：低通后的误差变化率 ｜ 单位 (count/50ms)/s ｜ 写：outerLoop（新值*0.3 + 旧值*0.7）｜
//   读：outerLoop 的 D 项 ｜ 100Hz。
float speedErrorDotFilt = 0.0f;  // 速度误差微分阻尼：低通后的误差变化率
// ------------------------------------------------------------
// 位置快速拉回
//
// 作用：车只要离开开机位置一点点，就立即给出反向STEP修正。
// 这一路直接读取编码器累计位置，400Hz更新，不等待50ms速度窗口。
// ------------------------------------------------------------
// 标准串级位置外环：位置误差先生成一个受限目标速度，不直接抢占STEP输出。
// positionKp（X）：位置 P 外环增益 / 运动控制 v2 总开关 ｜ 单位 (count/50ms)/count ｜ 默认 0.02。
//   写：panel X/LOAD/DEF ｜ 读：control::outerLoop(v2 位置环)/remote 运动计划 ｜ 100Hz。
//   （注：上方“位置快速拉回…400Hz 直接读取编码器…立即给反向 STEP 修正”与当前实现不符：
//    现在位置环在 remote/position_jog.cpp，只生成受限目标速度、不直接抢占 STEP；cascade 只保存参数与诊断量。）
float positionKp = 0.02f;  // X：启用小增益位置环；置 0 仍可关闭。
// MAX_POSITION_RETURN_SPEED（Y）：位置环修正量(trim)限幅 ｜ 单位 count/50ms ｜ 默认 2.0(v2，≈3.7mm/s)｜
//   写：panel Y/LOAD/DEF ｜ 读：control::outerLoop(v2 trim)/remote 运动计划 ｜ 100Hz。
float MAX_POSITION_RETURN_SPEED = 2.0f;  // v2：位置环输出限幅 2.0 count/50ms（≈3.7mm/s），旧 0.30 太小。
// POSITION_DEADBAND_COUNT（M）：位置死区 ｜ 单位 平均编码器 count ｜ 默认 2（v2，≈0.19mm）｜
//   写：panel M/LOAD/DEF ｜ 读：control::outerLoop(v2 位置环)/remote 运动计划 ｜ 100Hz。
float POSITION_DEADBAND_COUNT = 2.0f;  // v2：位置死区 2 count（≈0.19mm），旧 12 会让起步迟钝。
// 位置串级外环诊断量
// positionError：位置误差 = targetVehiclePosition - vehiclePosition ｜ 单位 count ｜
//   写：remote 点动/位置保持、故障清零 ｜ 读：位置 P 外环、遥测第23列 ｜ 400Hz 更新/100Hz 使用。
float positionError = 0.0f;
// positionSpeedTarget：位置环生成的目标速度 ｜ 单位 count/50ms ｜ 写：remote 位置保持/运动计划、outerLoop(点动)、
//   故障清零 ｜ 读：遥测第11列、remote/main ｜ 100Hz。
float positionSpeedTarget = 0.0f;
// rampTargetCount：运动控制 v2 的位置斜坡目标 ｜ 单位 平均编码器 count ｜
//   每 100Hz 走一步：+= speedCmd * MOTION_RAMP_DT_RATIO（SP=30 → 600 count/s ≈ 55.5mm/s）。
//   单位换算：1 count/50ms = 20 count/s = 1.85mm/s（10.8 count = 1mm）。
//   写：outerLoop（v2）、clearMotionIntegrator（故障路径锁到 vehiclePosition）｜
//   读：outerLoop 位置环、遥测（无）｜ 100Hz。
float rampTargetCount = 0.0f;

// 遥测第 19 列：外环时刻的 vehicleSpeed 快照（原预测速度列位，值不变）
// telemetrySpeedSnapshot100Hz：外环时刻的 vehicleSpeed 快照（遥测第19列，列位/语义固定）｜ 单位 count/50ms ｜
//   写：outerLoop/故障清零 ｜ 读：遥测第19列 ｜ 100Hz。
float telemetrySpeedSnapshot100Hz = 0.0f;

// 速度环整体关闭时，请求远控清零 jog 倾角（由 main 立即转发 remote::resetLean()）
// leanResetRequested：请求清零 jog 倾角的握手标志 ｜ bool ｜ 写：outerLoop（速度环 K/I/D 全 0 时置 true）｜
//   读：main.cpp 100Hz 分支（转发 remote::resetLean() 后清 false）｜ 事件型。
bool leanResetRequested = false;

namespace control {

// speedMeasTauS：速度测量一阶低通时间常数（运行时可变）｜ 单位 s ｜ 0=禁用（直接透传）｜
//   初值 = core/cfg.h 默认 0.15；写：panel `Q <秒>`（钳 SPEED_MEAS_TAU_MIN_S~MAX_S）｜
//   读：outerLoop 每 100Hz 按 alpha=dt/(tau+dt) 现算（改 tau 立即生效）｜ 不持久化，重启回默认。
float speedMeasTauS = SPEED_MEAS_TAU_S;

// ============================================================
// 漂移拉回外环
// 成熟步进平衡车串级外环：100Hz速度PI -> 小目标倾角。
// 编码器增量换算为既有count/50ms量纲，保持参数和遥测单位不变。
// ============================================================
// positionLoopActive：运动控制 v2 的运行时总开关（无参/无返回 true=走 v2）。
// 判据：positionKp(面板 X) > 0.0001。X=0 → 旧路径（见外层 outerLoop 内注释），可随时回退对比。
// 调用：outerLoop/mixMotors @400Hz-100Hz、remote 驻车 hold @100Hz。
bool positionLoopActive() {
  return positionKp > 0.0001f;
}

// ============================================================
// 运动控制 v2（2026-11-20）：SP → 位置斜坡 → 位置环(X/Y/M) → 速度 PI(K/I/D) → N 限幅 → 直立 PD
//
// 为什么改成这样（详见 docs/research/STEPPER-CODE-STUDY.md）：
//   旧结构是"速度误差 × K 直接变倾角"，只要 K*err 打不满/被 N=0.8° 卡住，车就只会"点动"；
//   四个能跑的步进平衡车工程都是"速度指令 → 位置参考（斜坡/积分）→ 位置环 → 速度环"，
//   让位置目标是连续变化的，倾角才能持续存在。
//
// 数据流（100Hz）：
//   speedCmd[count/50ms]
//     └─ rampTargetCount -= speedCmd*0.2   (SP 命令 → 位置斜坡；SP=0 时保持停车目标；
//                                          仅运动时夹 vehiclePosition±POS_ERR_CLAMP 防堵转跑远)
//          └─ posErr = clamp(rampTargetCount - vehiclePosition, ±POS_ERR_CLAMP)，再扣死区 M
//               └─ trim = clamp(X*posErr, ±Y)                 [位置环只修残差，±Y 是修正量限幅]
//                    └─ velCmd = clamp(speedCmd + trim, ±MS)   [前馈 = 指令速度本身]
//                         └─ speedError = velCmd - vehicleSpeed
//                              └─ P=speedKp*err, I=speedKi*∫err, D=speedKd*d(err)/dt
//                                   └─ speedAngleCorrection → updateAuthority → targetBalanceAngle
//                                        └─ 直立 PD（400Hz，不变）
//
// X=0（positionKp<=0.0001）→ 完全走旧路径：velCmd = targetForwardSpeed（SP 非 0 时= speedCmd，
//   SP=0 时= remote 驻车 hold/运动计划给出的值），不推进斜坡、不算 trim/POS_ERR_CLAMP、
//   不启用 MIN_HZ、remote 驻车 hold 恢复；用于 A/B 回退对比
//   （配 K=+0.10/I=0/N=0.8 即与 2026-11-20 之前的物理行为一致；旧文档里的 K=-0.10 是错误极性）。
//
// outerLoop：100Hz 外环（无返回）。调用：main.cpp loop 每 4 个 400Hz 拍一次（10ms），
//   仅在 remote::tick100() 返回 false（运动驱动未接管）时调用。
// 参数：jogPositionControl=位置点动调度中；jogAngleControl=jog 倾角/位置状态机忙；motionWasBusy=^ 运动接管；
//   manualPitchBusy=手动俯仰忙；jogLeanOffset=点动倾角 deg。
void outerLoop(bool jogPositionControl, bool jogAngleControl, bool motionWasBusy,
               bool manualPitchBusy, float jogLeanOffset) {
  // ---- SP 链路超时看护（2026-11-25，ROS 接入 R2 硬前置）----
  // 谁写时间戳：panel/cmd.cpp 的 SP 分支（每次收到 SP 都刷新，含 SP 0 = 正常停车，不触发）。
  // 谁检查：本函数 100Hz（main loop 每 4 个 400Hz 拍一次）⇒ 实际触发延迟 SP_CMD_TIMEOUT_MS+0~10ms。
  // 触发条件：≥500ms 无新 SP **且** speedCmd != 0（只在确实要求运动时判，静止/SP=0 不会误触发）。
  // 动作：speedCmd=0 + clearMotionIntegrator() —— 与故障路径同一语义（清速度积分 + 位置斜坡锁到
  //   当前 vehiclePosition + 速度测量低通复位），**不要**在这里重复实现清零逻辑。
  //   只清 speedCmd 不够：v2 路径里位置环的旧斜坡/积分还会继续推车。
  // 不在此处发 BLE：只累计 spTimeoutCount，由 `!` 诊断读取（9600 波特带宽紧张，失联期间不刷屏）。
  if (speedCmd != 0.0f && (uint32_t)(millis() - lastSpeedCmdMs) >= SP_CMD_TIMEOUT_MS) {
    speedCmd = 0.0f;
    clearMotionIntegrator();   // 速度积分清零 + 位置斜坡锁到当前 vehiclePosition
    spTimeoutCount++;
  }
  // ---- SP 速度指令：唯一的速度设定入口 ----
  // 与 ^ 手动通路互斥：^ 正在动作时清掉 SP，避免两套通路同时写目标速度。
  if (motionWasBusy) {
    speedCmd = 0.0f;
  }

  float velCmd = 0.0f;  // 速度环的目标速度 [count/50ms]
  if (positionLoopActive()) {
    // ================= 运动控制 v2 =================
    // ① 位置斜坡：只在 100Hz 外环推进一步（10ms/50ms = 0.2）。
    if (jogPositionControl) {
      // 定距参考由现有 PositionJog 轨迹推进，禁止被 SP=0 的驻车分支覆盖。
      rampTargetCount = targetVehiclePosition;
    } else if (speedCmd != 0.0f) {
      rampTargetCount -= speedCmd * MOTION_RAMP_DT_RATIO; // legacy position: backward positive
      // 运动时限制参考超前量，防堵转后放开窜车；驻车时只限误差，不移动停车点。
      rampTargetCount = clampf(rampTargetCount,
                               vehiclePosition - POS_ERR_CLAMP,
                               vehiclePosition + POS_ERR_CLAMP);
      targetVehiclePosition = rampTargetCount;
    } else {
      // SP=0：使用事件级捕获的停车点；静止期间不能每拍跟随实际位置。
      // remote 在启用、停车、手动控制交接及故障恢复时重建目标。
      rampTargetCount = targetVehiclePosition;
      speedIntegral = 0.0f;  // 同时清速度积分（Lead：SP=0 时积分必须归零，防停车后倒溜）
    }
    positionError = rampTargetCount - vehiclePosition; // 遥测与实际位置环共用同一个目标。
    // ② 位置环：误差先钳位（防大误差一次性拽飞），再扣死区 M（小误差不进 P，避免死区边缘抖）。
    float posErr = rampTargetCount - vehiclePosition;
    posErr = clampf(posErr, - POS_ERR_CLAMP, POS_ERR_CLAMP);
    if (posErr > POSITION_DEADBAND_COUNT) posErr -= POSITION_DEADBAND_COUNT;
    else if (posErr < - POSITION_DEADBAND_COUNT) posErr += POSITION_DEADBAND_COUNT;
    else posErr = 0.0f;
    // ③ 位置环只修残差：trim = X*posErr，限幅 Y（2.0 ≈ 3.7mm/s 的修偏能力，不限制巡航）。
    float trim = clampf(-positionKp * posErr, - MAX_POSITION_RETURN_SPEED, MAX_POSITION_RETURN_SPEED);
    // ④ 速度前馈：指令速度本身直接作为目标速度（不经过 Y），位置环只补摩擦/滞后残差。
    //    稳态 posErr→0（前馈已给足），这就是 lgitrt(velocity_error = v - (requested+pos_correction))
    //    与 kamilpinas(set_pos = pos + v*0.05) 的同一结构。
    // ⑤ 最后安全钳：总目标速度仍受 MS(MAX_TARGET_FORWARD_SPEED) 约束。
    velCmd = (jogPositionControl ? targetForwardSpeed : speedCmd) + trim;
    velCmd = clampf(velCmd, - MAX_TARGET_FORWARD_SPEED, MAX_TARGET_FORWARD_SPEED);
    // 遥测第11列继续表示"位置环参与后的目标速度"；targetForwardSpeed 同步成实际目标速度。
    positionSpeedTarget = velCmd;
    targetForwardSpeed = velCmd;
  } else {
    // ================= X=0：旧路径（2026-11-20 之前的行为，用于 A/B 回退）=================
    // 旧行为：targetForwardSpeed 由 remote（驻车 hold / 运动计划）维护，SP 非 0 时被 SP 覆盖。
    if (speedCmd != 0.0f) {
      targetForwardSpeed = speedCmd;  // 直接进入下面的经典速度 PI
    }
    if (jogPositionControl) positionSpeedTarget = targetForwardSpeed;
    // --------------------------------------------------------
    // 5. 总目标速度安全限幅
    // --------------------------------------------------------
    if (targetForwardSpeed > MAX_TARGET_FORWARD_SPEED) {
      targetForwardSpeed = MAX_TARGET_FORWARD_SPEED;
    }
    if (targetForwardSpeed < - MAX_TARGET_FORWARD_SPEED) {
      targetForwardSpeed = - MAX_TARGET_FORWARD_SPEED;
    }
    velCmd = targetForwardSpeed;
  }
  // --------------------------------------------------------
  // 6. 速度误差（v2：velCmd 来自位置环；X=0：来自 targetForwardSpeed）
  // --------------------------------------------------------
  // 速度环用"测量低通后"的速度（2026-11-23 task-13 启用；此前 vehicleSpeedFiltered=vehicleSpeed 直接透传）：
  //   一阶 IIR：vehicleSpeedFiltered += (vehicleSpeed - vehicleSpeedFiltered) * alpha
  //   外环 100Hz ⇒ dt = CONTROL_DT×4 = 0.01s；alpha = dt/(tau+dt)。
  //   tau=0.15 → alpha = 0.01/0.16 = 0.0625（转折频率≈1.06Hz；实测 1Hz 振型处约 −3dB/45° 滞后）。
  //   tau<=0（面板 `Q 0` 禁用）→ alpha=1 → 直接透传，回到原始瞬时速度。
  //   tau 每拍现算：`Q` 命令改完下一拍立即生效（上机扫参不用重烧）。
  //   **vehicleSpeed 本身不动**（D 列 17 仍是 raw Kalman 速度），本滤波只服务速度环内部。
  const float speedFilterDt = CONTROL_DT * 4.0f;
  const float speedFilterAlpha = (speedMeasTauS > 0.0f)
                                   ? speedFilterDt / (speedMeasTauS + speedFilterDt)
                                   : 1.0f;
  // Legacy position and velocity are positive backward; speedCmd is positive forward.
  vehicleSpeedFiltered += (-vehicleSpeed - vehicleSpeedFiltered) * speedFilterAlpha;
  speedError = velCmd - vehicleSpeedFiltered;
  // --------------------------------------------------------
  // 7. 速度PI生成目标角
  // --------------------------------------------------------
  // 经典速度PI目标角通道：100Hz更新。
  // 微分：100Hz 下 (err-errPrev)/0.01s 等价 ×100，得到 count/50ms 每秒的变化率；随后 0.7/0.3 一阶低通。
  float speedErrDot = (speedError - speedErrorPrev) * 100.0f;
  speedErrorDotFilt = 0.7f * speedErrorDotFilt + 0.3f * speedErrDot;  // 低通滤噪声
  speedErrorPrev = speedError;
  // --------------------------------------------------------
  // 6b. 速度误差死区（速度估计修复 2026-11-23）
  // --------------------------------------------------------
  // |speedError| < SPEED_ERROR_DEADBAND(J=0.5 count/50ms) 视为 0：静止时不再追估计噪声，
  // 避免速度环把残余噪声放大成目标角来回摆。死区与积分门控用同一个 J，口径一致。
  // 放在 P 之前（D 项用死区前的原始误差，积分门控行为不变：|err|<J 本来也不累积）。
  // 位置模式中，小位置修正不能被 J 吞掉；J 仅抑制零附近速度噪声的阻尼项。
  // 定距和到位后的驻车使用同一规则，避免累积到几毫米才突然开始拉回。
  if (positionLoopActive() && fabsf(vehicleSpeedFiltered) < SPEED_ERROR_DEADBAND) {
    speedError = velCmd;
  } else if (!positionLoopActive() && fabsf(speedError) < SPEED_ERROR_DEADBAND) {
    speedError = 0.0f;
  }
  speedPContribution = speedKp * speedError;
  float speedDContribution = speedKd * speedErrorDotFilt;
  // 条件积分 + 抗饱和：禁止在外环无权限或输出继续撞向N限幅时累积。
  // v2 额外"停车保持清零"：SP=0 时每拍清积分，防止积分残留造成停车后溜车。
  const bool holdStill = positionLoopActive() && speedCmd == 0.0f;
  if (holdStill || jogAngleControl || manualPitchBusy || fabsf(speedKi) < 0.000001f) {
    speedIntegral = 0.0f;
  } else if (outerLoopAuthority >= 0.2f && fabsf(speedError) > SPEED_ERROR_DEADBAND) {
    float candidateIntegral = speedIntegral + speedError * 0.01f;
    if (candidateIntegral > SPEED_INTEGRAL_LIMIT) candidateIntegral = SPEED_INTEGRAL_LIMIT;
    else if (candidateIntegral < - SPEED_INTEGRAL_LIMIT) candidateIntegral = - SPEED_INTEGRAL_LIMIT;
    // I 与 K 同号 ⇒ 与 P 同向（见 speedKi 注释）；下方 speedIContribution 同式。
    float currentUnclamped = speedLoopDirection * (speedPContribution + speedKi * speedIntegral + speedDContribution);
    float candidateUnclamped = speedLoopDirection * (speedPContribution + speedKi * candidateIntegral + speedDContribution);
    if (fabsf(candidateUnclamped) <= MAX_SPEED_ANGLE || fabsf(candidateUnclamped) < fabsf(currentUnclamped)) {
      speedIntegral = candidateIntegral;
    }
  }
  speedIContribution = speedKi * speedIntegral;  // I 与 K 同号 ⇒ 与 P 同向（统一乘 dir=-1 的约定）
  // Manual forward/reverse uses the operator target with P/D only; no hidden I trim.
  // 量纲逐项：P=speedKp[deg/(count/50ms)]×err[count/50ms]→deg；I=speedKi[deg/((count/50ms)·s)]×integral→deg；
  //   D=speedKd[deg·s/(count/50ms)]×dot[(count/50ms)/s]→deg；dir[±1] 只翻符号；jogLeanOffset 直接加在限幅前。
  speedAngleUnclamped = speedLoopDirection * (speedPContribution + speedIContribution + speedDContribution) + jogLeanOffset;
  float desiredSpeedAngle = speedAngleUnclamped;
  // 遥测第 19 列：保留外环时刻的速度快照（原预测速度列位，数值不变）。
  telemetrySpeedSnapshot100Hz = vehicleSpeed;
  if (desiredSpeedAngle > MAX_SPEED_ANGLE) desiredSpeedAngle = MAX_SPEED_ANGLE;
  if (desiredSpeedAngle < - MAX_SPEED_ANGLE) desiredSpeedAngle = - MAX_SPEED_ANGLE;
  speedAngleLimited = desiredSpeedAngle;
  // 速度环全部关闭时立即清零历史修正，保证纯直立环测试不被残留目标角污染。
  if (fabsf(speedKp) < 0.000001f && fabsf(speedKi) < 0.000001f && fabsf(speedKd) < 0.000001f) {
    leanResetRequested = true;
    speedAngleCorrection = 0.0f;
    speedIntegral = 0.0f;
    speedPContribution = 0.0f;
    speedIContribution = 0.0f;
    speedAngleUnclamped = 0.0f;
    speedAngleLimited = 0.0f;
    speedErrorDotFilt = 0.0f;
    speedErrorPrev = speedError;
    telemetrySpeedSnapshot100Hz = vehicleSpeed;
    positionSpeedTarget = 0.0f;
    targetForwardSpeed = 0.0f;
  } else {
  // slew：每 100Hz 拍朝目标最多挪 0.10° ⇒ 最大 10°/s，防目标角阶跃直接砸进直立环。
    float speedAngleDelta = desiredSpeedAngle - speedAngleCorrection;
    if (speedAngleDelta > SPEED_ANGLE_SLEW_DEG_PER_UPDATE) speedAngleDelta = SPEED_ANGLE_SLEW_DEG_PER_UPDATE;
    else if (speedAngleDelta < - SPEED_ANGLE_SLEW_DEG_PER_UPDATE) speedAngleDelta = - SPEED_ANGLE_SLEW_DEG_PER_UPDATE;
    speedAngleCorrection += speedAngleDelta;
  }
}

// ============================================================
// 外环权限管理
//
// 使用相对机械平衡角，而不是相对 targetBalanceAngle。
// 这样速度PI改变目标角时，不会影响“大角度判定”。
// ============================================================
// updateAuthority：400Hz 外环权限 + 目标角合成（无返回）。调用：main.cpp loop 每拍。
// 参数：normalAuthority=手动俯仰正常权限 0~1（ManualPitchControl 平滑驻留）；leanOffset=运动倾角 deg。
// ① 相对机械平衡角判定：uprightError=pitch-O（不用 targetBalanceAngle，避免速度环改目标反过来影响权限判定）；
// ② |err|<=F(5°) → authority=1；F~G(5~10°) 线性降到 0；>=G → 0；
// ③ pitchOffset=normalAuthority*speedAngleCorrection+leanOffset；
//    targetBalanceAngle=O+authority*pitchOffset（大角度时 target 回落到 O，直立 PD 全力救车）；
// ④ authority<0.2 时 speedIntegral*=0.95（每 400Hz 拍；1s 后约 1e-9，防恢复后旧积分推车）。
// 边界：normalAuthority/leanOffset 均为有限值（由 remote 状态机保证）；authority 限在 0~1。
void updateAuthority(float normalAuthority, float leanOffset) {
  float uprightError = pitch - balanceAngleOffset;
  float absUprightError = fabsf(uprightError);
  if (absUprightError <= OUTER_FULL_ANGLE_DEG) {
    outerLoopAuthority = 1.0f;
  } else if (absUprightError < OUTER_DISABLE_ANGLE_DEG) {
    outerLoopAuthority = (OUTER_DISABLE_ANGLE_DEG - absUprightError) / (OUTER_DISABLE_ANGLE_DEG - OUTER_FULL_ANGLE_DEG);
  } else {
    outerLoopAuthority = 0.0f;
  }
  // 目标角必须受同一个权限控制。
  // 大角度时直接回到机械平衡角，让直立PD全力救车。
  // Normal operation uses the speed-loop angle; held motion replaces it smoothly.
  // The held angle is relative to O. 2026-11-05：前后运动改为速度闭环，不再写死角度。
  float pitchOffset = clampf(normalAuthority * speedAngleCorrection + leanOffset,
                             -MAX_SPEED_ANGLE, MAX_SPEED_ANGLE); // N bounds feedback + feedforward together
  targetBalanceAngle = balanceAngleOffset + outerLoopAuthority * pitchOffset;
  // 大角度时释放历史积分，避免恢复后旧积分继续把车推走
  if (outerLoopAuthority < 0.2f) {
    speedIntegral *= SPEED_INTEGRAL_DECAY_BIG_ANGLE;
  }

}

// ============================================================
// ^ 运动驱动接管时清零速度环历史（原 updateOuterLoop 运动分支里的 3 行清零）
// ============================================================
// clearSpeedLoopForMotionBypass：^ 运动驱动接管时清速度环历史（无参/无返回）。
// 清：speedError/speedIntegral/speedErrorPrev/speedErrorDotFilt/P项/I项/修正角/未限幅量/限幅量。
// 调用：remote::motionDriveTick（100Hz，运动入口与释放段）｜ 防止运动接管瞬间速度环残留把目标角顶跳。
void clearSpeedLoopForMotionBypass() {
  speedError = speedIntegral = speedErrorPrev = speedErrorDotFilt = 0.0f;
  speedPContribution = speedIContribution = 0.0f;
  speedAngleCorrection = speedAngleUnclamped = speedAngleLimited = 0.0f;
}

// ============================================================
// 故障/保护路径清运动积分与位置参考（IMU 失效 / 倒地 / 掉拍）
// ============================================================
// clearMotionIntegrator：清速度积分 + 把位置斜坡目标锁到当前实际位置（无返回）。
// 调用：control::clearOutputDiagnostics()（三条保护路径共用）｜ main.cpp 倒地分支随后再把
//   vehiclePosition 归零，并同步把 rampTargetCount 置 0（见 main.cpp 倒地块注释）。
// 边界：必须在 positionHold/位置更新之后、下一拍 outerLoop 之前调用，否则 ramp 会用旧位置。
void clearMotionIntegrator() {
  speedIntegral = 0.0f;
  rampTargetCount = vehiclePosition;
  targetVehiclePosition = vehiclePosition; // 故障/超时重建停车点，恢复后不追旧目标。
  // 速度测量低通复位：故障恢复不拖旧滤波值，下一拍从当前原始速度重新收敛（task-13）。
  vehicleSpeedFiltered = -vehicleSpeed; // controller coordinate: forward positive
}

}  // namespace control
