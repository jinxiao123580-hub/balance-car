# 已撤回：本轮控制修改

用户要求恢复接手前版本，本报告下述内容仅保留为历史测试记录，已不代表当前固件。源码已恢复至接手前 HEAD c3e2e79，原版构建通过（Flash 92304B / RAM 8400B），已按用户要求重新烧录；ST-Link 返回 Programming Finished / Verified OK / Resetting Target。新增上电锁定及本轮控制改动均已撤回。

# 平衡车控制接手记录（2026-11-25）

当前源码入口：`D:\AI项目总库\02_机器人与机械工程\PlatformIO项目\pinghengche\balance-car-showcase`。
固件标识 `20261125S SAFETY=1`，分支沿用 `feature/motion-v2`。未提交、未推送，保留 DSH 现有日志和未跟踪资料。

## 已落实

- 保留 D/G 历史位置与速度坐标（正=后退）；在串级控制入口转换为正=前进。目标角方向单独命名 `FORWARD_LEAN_SIGN`。v2 位置斜坡和位置残差转换同步修正。手推独立实物验证另记。
- 反馈、前馈和手动通路合成后再受 N 和 0.8° 调试硬上限约束；总目标角变化率 2°/s。大角度撤销外环权限时立即归零，不等待斜坡。前馈暂为 0。
- SP 目标参考以 8 count/50ms/s 加速、12 count/50ms/s 减速，换向先经过零。SP 0 保留速度负反馈制动，不用 K 0 代替停车。实际停车距离尚待实车验收。
- 新版上电锁定 STEP。ST、IMU 连续失效、25° 偏离、98% 输出限幅持续 300ms、释放后 2s 不收敛及非法控制增益触发锁定。25° 是调试兜底，不是已验证的物理安全阈值。
- 锁定状态由两个底层 setMotor 入口再次拦截，参数调整、SP 0、新 SP 均不能解除。显式 SR 要求新鲜 IMU、相对 O 偏离 ≤1°、编码器连续 500ms 静止、无 SP 请求、非负有限 PID 增益。停止 STEP 后车可能倒下，必须物理支撑。
- 锁定时保持编码器/里程/姿态遥测更新，可在不使能电机时手推核对方向。
- 多行 ! 诊断改成逐行非阻塞入队，修复 768B 回复缓冲溢出时整个诊断消失的问题。
- 日志分析修复下标与设备毫秒混用，修复跨非连续效应段合并；结果写入独立 `analysis_20261125.codex.json`，保留原结果。
- 新 `safe_motion_test.py` 每轮只允许一个小 SP 脉冲，监控覆盖释放阶段；异常 ST 锁定且整轮结束，不恢复 K、不改 O、不 SAVE、不自动 SR。旧 `ble_sptest.py` 停用并引导到新脚本，其他历史试验脚本仅作历史资料。

## 已验证及证据

- 实际串级控制函数和策略：18 组场景通过（反馈方向、超速反向修正、v2 坐标、总倾角上限、失联减速等）。
- 实际 ST/SR 解析片段、安全实现、setMotor 门控：10 组场景通过。
- 实际回复缓冲类：3 组场景通过（多行超 768B、单行溢出恢复、析构尾行）。
- 主机守卫：3 个测试通过（释放段行程异常持久锁定、遥测过期/总偏角、速度缩放）。这些是源码/主机验证，不代表动力学或实物验收通过。
- PlatformIO STM32 构建通过；最终映像 Flash 94368B、RAM 8448B。ST-Link Programming Finished / Verified OK。
- 产物位于 `docs/validation/firmware/20261125S/`，附 SHA256。
- 蓝牙已确认 FW 标识、ST ok、SP ok 0.000、锁定保持。早期成功回读 `analysis/20261125/codex_readback_203054.log`：71 个 G 帧控制输出全为 0。最终映像保留同一锁定门控，并新增锁定时测量更新。
- 回读保存参数 O=1.10、K=0.10、I=0、N=0.80、X=0；历史 O=0.50 是此前未保存的 RAM 值。本轮尚未改 O 或执行 SAVE。

## 继续验收

1. 先保持锁定，人工向车头方向推 1～2cm，核对历史 pos/v 负值与控制器正前进坐标；记录当前安装方向，不能用模型自检代替实测。
2. 确认现场平衡点，支撑车体，静止直立后显式 SR；完整监控零速驻留、一个小脉冲及释放。未达到位移显著超过静止噪声及停车收敛前，不宣布双向运动通过。
3. 通过上述检查再逐步扩大 SP/持续时间；不得恢复旧的连续双向扫幅。
4. ROS 的原始解析字段格式保留；ROS odom/body 坐标规范仍需单独核对，R1 回放通过不能代表 R2 真车通过。

## 复现

```powershell
& .\software\ble-panel\.venv\Scripts\python.exe software/firmware/test/run_motion_safety_regressions.py
& .\software\ble-panel\.venv\Scripts\python.exe software/firmware/test/run_reply_regressions.py
& .\software\ble-panel\.venv\Scripts\python.exe software/analysis/test_safe_motion_test.py
& .\software\ble-panel\.venv\Scripts\python.exe software/analysis/check_motion_takeover.py --estop
```

`check_motion_takeover.py` 只检查并保持锁定。`capture_locked_push.py` 只发 ST 和查询，不发 SR 或非零速度。

## 锁定手推采集（20:34～20:35）

`analysis/20261125/codex_push_203450.log` 收到 208 个 G 帧，STEP 控制输出全为 0。
编码器位置范围约 0.51～1.34mm，净变化 -0.74mm；没有记录到要求的 10～20mm 滚动。
因此这一轮只证明锁定期间遥测持续更新，**不能据此宣布物理方向校准通过**。需用户确认是否实际滚动车轮、是否存在步进驱动器保持力矩或编码器接触问题，再复测。尚未发送 SR 或非零 SP。
