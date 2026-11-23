# Phase A 规格：只修逻辑缺陷（不动稳定性/调参）

> 原则：本轮**只改"逻辑上错误/不完整"的地方**。不调增益、不改控制结构、不加新功能。
> 依据：Codex 评审（2026-11-23）+ Lead 逐条代码核验。
> 分支：`feature/motion-v2`（HEAD `86cd07b`，Flash 90308B / RAM 8372B）。

> ⚠️ **2026-11-23 极性更正**：本文中"speedKp 必须为负 / `K=-0.10` 稳定"的结论**已否证**。
> 实测 `K=-0.10` 是正反馈（静置 20s 摆 139mm、Δ→46.7° 触发保护）；`K=+0.10` 才稳（摆 7.2~8.0mm、漂移 +0.01mm/s）。
> 现默认 `K=+0.10`；接口 `SP>0=后退` 由内部取反（`speedCmd = -value`）保证，`speedLoopDirection` 保持 -1。

---

## L1（P0）IMU 每拍被读两次，第二次失败被忽略

**现状**：`main.cpp:325` 显式 `if (!control::readBMI270())`；`main.cpp:358` 又调 `control::tick400()`，
而 `speed_est.cpp` 的 `tick400()` 内部**再调一次** `readBMI270()`，且其返回值被丢弃。
后果：400Hz 下 I2C 流量翻倍；第二次失败时 `updateAttitude()` 用旧数据继续跑，保护逻辑看不到。

**修法**：
- 删除 `main.cpp` 里显式的 `readBMI270()` 代码块；
- 改为 `if (!control::tick400()) { ...原来的失败处理... }`（保持原有 `imuFailCount` 分级与停机清状态逻辑不变）；
- 保证"失败处理 → 计数器"只有一条路径。

## L2（P0）故障复位不完整：`speedCmd` 与新测速历史未清

**现状**：故障/倒地只清 `speedIntegral` 与 `rampTargetCount`（`balance.cpp:261` → `clearMotionIntegrator()`）；
`speedCmd` 只在"手动通路互斥"处被清（`cascade.cpp:247`），**故障路径不清**；
`speed_est.cpp` 新增的 `posDiffSpeed/posDiffRef/posDiffDivider/speedMismatchCount` 没有复位入口。

**修法**：
1. `speed_est.{h,cpp}` 新增 `void resetSpeedEstimator()`：清零 `posDiffSpeed/posDiffRef/posDiffDivider/speedMismatchCount`、
   并把 `posDiffRef` 标记为"下一窗重新取基准"（用 `bool posDiffSeeded`，未 seeded 时第一窗只取基准不产速度）；
2. `clearMotionIntegrator()`（或 `clearOutputDiagnostics()`）里追加 `speedCmd = 0.0f;` 与 `resetSpeedEstimator();`
   ——注意：`clearMotionIntegrator` 若还有别的调用点，需确认"清 SP"在那里是否也合理；不合理就放到 `clearOutputDiagnostics()`；
3. 倒地路径同样要清（它已调用 `clearOutputDiagnostics()`，确认覆盖即可）。

## L3（P0）倒地只清 `vehiclePosition`，没清里程计内部状态

**现状**：`main.cpp:422` 只 `vehiclePosition = 0.0f;`；`positionOdom` 有 `reset(int32_t a,int32_t b)`（`position_jog.h:34`）
但**全项目从未调用**。下一拍 `positionOdom.update()` 会用旧计数返回旧位置，把 `vehiclePosition` 又写回去。

**修法**：倒地分支在拿到 `resetCount1/resetCount2`（已有关中断快照）后调用
`positionOdom.reset(resetCount1, resetCount2);`，再置 `vehiclePosition=0`。
（注意头文件已 include 顺序：main.cpp 已 include `remote/position_jog.h`。）

## L4（P0→P1）SAVE 可能触发运行中扇区擦除（1~2 秒停机）

**现状**：`param_store.h:206-227`，`save()` 在"无有效记录"或"当前扇区写满"时会 `eraseSector()`（F4 128KB 扇区，
擦除 1~2s），而 `params.cpp:145` 的 `paramWriteAllowed()` 只检查"手动通路/点动/IMU"，**不检查是否允许擦除**。
普通追加写只有 ~1–3ms（可接受），真正危险的是擦除路径。

**修法**：
1. `param_store::save(..., bool allowErase)` 增加参数；需要擦除而 `allowErase==false` 时**直接返回 false**（不擦）；
2. 运行期 `params.cpp` 的 SAVE 传 `allowErase=false`，失败时回显
   `ERR:SAVE needs power-cycle (sector erase deferred)`；
3. 开机 `paramStorageBoot()` 里已有的 `prepare()` 保持 `allowErase=true`（开机擦除是安全的）；
4. 在 `?` 回显旁补一个字段或在 `!` 诊断里给出 "save slots left"（可选，不强制）。

## L5（P1）慢速位置差分硬替换快反馈 —— 降级为诊断

**现状**：`speed_est.cpp:279` `vehicleSpeed = posDiffSpeed;`（100ms 平均 + 低通），直接把 10ms 编码器/Kalman 融合速度覆盖。
两者时间尺度不同；若车体真在做 1~2Hz 摆动，100ms 平均≈0，硬替换会把真实摆动当成"零速度"，速度环失去阻尼。

**修法（只降级，不删代码）**：
- 删除对 `vehicleSpeed` 的赋值与 `speedKalmanP` 重置；
- 保留一致性比较，仅累加诊断计数：`speedMismatchEvents++`、记录 `lastMismatchDiff`（供 `!` 诊断输出）；
- 关闭 `imuSpeedPredictionTrust=0` 的低速门控（`speed_est.cpp` 里那行）→ 恢复由 `attitude.cpp` 给出的 3 档 trust；
- `posDiffSpeed` 继续计算，供诊断/对比使用（不参与控制）。

## L6（P0）默认值回到已实测的保守基线

**现状**：`cascade.cpp:21/27/39` 默认 `K=-0.03、I=-0.30、N=2.0`，`positionKp=0.02`（v2 开）、`MIN_HZ=60`。
其中 `I=-0.30 + N=2.0` 组合在 2026-11-20 实测**直接翻车**。

**修法（只改默认值，不动公式）**：
- `speedKp = -0.10f`、`speedKi = 0.0f`、`MAX_SPEED_ANGLE = 0.8f`、`speedKd = 0.0f`；
- `positionKp = 0.0f`（v2 默认关，可用 `X 0.02` 打开做对比）；
- `MIN_HZ = 0.0f`（等效禁用，保留代码与注释说明"等测速问题定位后恢复"）；
- `MAX_TARGET_FORWARD_SPEED = 30.0f` 不变。
- 注释写清：**闪存里已有 SAVE 记录时，这些默认值不生效**（影响面仅"新刷/擦除后/DEF"）。

## L7 文档纠正（P2，顺手）

`docs/research/STEPPER-CODE-STUDY.md`：
- 纠正"本车缺位置斜坡/积分/最小速度"（现已实现，改为"已实现及当前限制"）；
- 删除/改写 L219 的 `I = 0.2~0.5` 推荐（反号且缺时间常数依据）→ 改成"I 必须与 K 同号，且量级 ≈ K/τ，τ=1~3s"；
- 纠正 L228 的 `targetPosition += speedCmd / 50.0f` → 正确是 `× 0.2`（=10ms/50ms）。

---

## 验收（本轮）

1. `pio run` 通过，记录 Flash/RAM；
2. 逐条给 **改前/改后 diff 摘要**，并说明"为什么这是逻辑修复而不是调参"；
3. 静态自检：`readBMI270` 在 `main.cpp` 中只出现 0 次（改由 tick400 内部唯一调用）；
   `speedCmd = 0` 出现在故障复位路径；`positionOdom.reset(` 出现在 main.cpp 倒地分支；
   `vehicleSpeed = posDiffSpeed` 全树 0 命中；`eraseSector` 只被 `allowErase=true` 的分支调用（运行期 SAVE 路径不可达）；
4. 默认值 grep：`K=-0.10 / I=0 / N=0.8 / X=0 / MIN_HZ=0`；
5. **不烧录**、不连 BLE；完成后回「可烧录」。

## 禁止

- 不做任何增益调整、不加新控制项、不改控制结构、不改 D/G 帧格式与 22 项参数表；
- 不改直立 PD / 姿态 Kalman / 速度 Kalman 的算法（只按 L5 降级）；
- 不动 `panel/` 的协议字段（L4 只加一个 allowErase 参数与错误文案）。
