# SPEC：运动控制符号规范化（消除双环冲突）

> 背景：2026-11-23 把 `speedKp` 改为正、并把 SP 在入口取反后，`SP ±8` 两个方向都往后退、
> Δ 冲到 40°。根因：SP 同时驱动**两套独立倾角闭环**——
> ① `control::cascade` 速度环（K/N）；② `remote::motion_drive` 前馈+误差环（feedForwardGain=0.06 + errorGain）。
> 两套各自带符号约定，只改一处就互相打架。本次做**结构性规范化**，不再打符号补丁。

## 1. 目标结构：一套反馈 + 一套前馈

```
SP(接口, + = 后退)
  └─[接口转换，唯一一次]→ speedCmd(内部, + = 前进)
       ├─[前馈，开环]  leanFF = kLeanFF * speedCmd        （不闭环、不积分、无误差项）
       └─[反馈，唯一闭环] 速度环 PI：corr = dir * (P + I + D)  ，clamp ±N
                          targetAngle = O + authority*(corr + leanFF)
```

**改动要点**
1. **`remote/motion_drive` 降级为纯前馈**：删除它的误差项与独立积分/状态机爬升逻辑，
   只保留 `leanFF = kLeanFF * speedCmd`（默认 kLeanFF=0.06 deg per count/50ms，沿用现值），
   输出并入 `remote::leanOffset()`；不再有自己的"参考速度→倾角"闭环。
2. **唯一反馈环保留在 `control::cascade`**（已是 PI 结构，I 默认 0）。
3. **符号只在一处定义**：`core/cfg.h` 新增
   ```c
   // 车体运动方向基准：+1 表示"内部正速度 = 前进"，-1 表示反装（电机/编码器方向反）
   const float BODY_FORWARD_SIGN = ...;   // 待实测标定后填
   ```
   所有需要方向的地方（`speedLoopDirection`、电机方向、motion_drive 前馈符号、遥测方向）**只能引用它**，
   禁止各模块写死 ±1。
4. **接口转换唯一一次**：`SP>0=后退` 在 `panel/cmd.cpp` 转成内部 `speedCmd`（+ = 前进）。
5. **一致性自检**：新增 `!` 诊断两行，便于上机判定符号链是否自洽：
   `dirCheck: SP>0 ⇒ speedCmd<0 ⇒ leanFF<0 ⇒ 目标角应低于 O`（打印实际值与符号）。

## 2. 待实测标定的唯一未知量（电池充满后做，5 分钟）

**物理基准测量（不依赖任何环）**：
1. `SP 0`、`K 0`、`X 0`（两套环都关）；
2. 发 `^ 1,0`（手动目标倾角 +1°）保持 2s，记录车体位移方向；
3. `^ 0,0` 停 2s，再发 `^ -1,0` 保持 2s，记录位移方向；
4. 得到"目标倾角 +1° → 车体往哪边走"的**物理符号**，写入 `BODY_FORWARD_SIGN`，并在
   `docs/validation/DYNAMICS-LIMITS.md` 记录为唯一基准（附原始位移数据）。

**验收（标定后）**：
- `SP +8` 2s → 后退（+pos）≥5mm；`SP -8` 2s → 前进（−pos）≥5mm；两发之间停 3s；
- `SP 0` 静置 20s：摆幅 ≤10mm、稳态 |Δ| ≤1.0°、无单边漂移；
- `K=0` 静置 20s 与 `K=+0.10` 静置 20s 对比：后者不应更差（反馈极性正确）。

## 3. 红线

- 不动直立 PD、姿态 Kalman、速度 Kalman 算法；
- 不改 D/G 帧格式、22 项参数表、`FORMAT_VERSION`；
- 不新增参数（`BODY_FORWARD_SIGN` 与 `kLeanFF` 都是编译期常量）；
- 不烧录（电池没电，等充满）；只做代码 + 构建 + 静态自检。
