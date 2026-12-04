# Codex → DSH：定距与稳定性接续（2026-11-27）

用户明确要求：“把这些改动告诉dsh，让dsh分析下继续做”。目的会话：**平衡车运动控制速度量程卡点交接**，`session-105f176a-6d4d-4485-9ace-9c3484947548`。请先读当前源码与下面证据，给出自己的判断并继续必要的最小修正、离线验证。

## 当前目标和用户约束

- 优先做到累计编码器位置闭环、双向定量移动，到位后保留原终点；同时减小目标附近的前后摆动。不要把瞬时平衡摆动速度等同于持续行驶速度。
- 倾向别人验证过的办法与最小修改，不希望复杂控制结构、重复控制通路或只增加倾角。没有证明后不要称实车已稳定或已准确走到10mm。
- **蓝牙按原面板/DSH方式连接，不自行试连接参数或自写探测脚本**。此前工具沙箱中的自写 Bleak 连接失败，最终通过项目原有 `open-panel.bat` 打开面板成功，回显与CSV正常；面板 BleClient 类在后续改动中经AST比较完全未变。
- 后续烧录等用户再明确说“烧录”。最近一次授权已经用于本次定距固件；不要自动重烧，也不要把只读检查变成非零实车运动指令。实车当前姿态/支撑情况未知。
- 不新增上电锁定，不为诊断随意把 K/L 改0或锁死电机。已有别人和Codex的未提交改动都保留，勿用 git reset/checkout 覆盖。

## 唯一工作目录与已烧录状态

仓库：`D:\AI项目总库\02_机器人与机械工程\PlatformIO项目\pinghengche\balance-car-showcase`。遵循总库索引；不要另建副本或继续旧默认工作区。

最新烧录环境 **wsc**（CONTROL_SCHEME=1，WSC_INTERNAL_VELOCITY_LOOP=0），2026-11-27 上传成功：`Programming Finished / Verified OK / Resetting Target`，8.952s，Flash **94720** / RAM **8456**。ELF SHA256：

`d54dcba28c5547c2f52b31e304ae1b211c981907b623cebd40872618c9a2ac8f`

归档：`docs/validation/firmware/20261126-distance-position/`，包含 `manifest.json`、`changes.patch`、wsc ELF/BIN、截图、`upload-20261127.log` 和 `upload-result-20261127.json`。**这版只验证写入，尚无烧录后的定距实车运动、参数回读与稳定性结果**。原驻车烧录包在 `firmware/20261126-parking-hold/`，原IMU包在 `firmware/20261126-imu-minimal/`。

## 实际改动

1. **姿态层既有最小修正**：坏acc也预测角度与协方差；3σ创新门控；必要时增大R约束单拍修正；bias只在低动态可信条件学习，保留±2°/s；Joseph协方差；修复pitchPrev输出永久卡旧角度；去掉绝对倾角>60°即不可信的判断。详见 `docs/validation/IMU-MINIMAL-FIX-20261126.md` 与 `docs/research/IMU-VIBRATION-OTHERS-20261126.md`。本轮定距没有继续改IMU。
2. **驻车目标修复**：J默认由2缩为其四分之一 **0.5**，X默认 **0.02**；SP起停、启用、手动交接、故障重建时捕获位置，静止不再每拍把目标改为实际位置。重复SP0不重捕获；倒地归零里程也同步目标。保留运动参考抗饱和，驻车只限误差，不拖动原停车点。
3. **恢复已有定距协议**：`~ id,delta`（count，±200，0取消），`& id`心跳。旧代码明确拒绝非零delta，且在全部scheme1下直接return false。现在只对原WSC内部速度模式拒绝，混合模式接既有cascade位置/速度环。起步要求X开启、K正、姿态/编码器可信且无其它运动。
4. 复用 PositionJog 平滑轨迹、参考限速/加速度、50count领先约束、500ms失联与12s总超时。参考位置进同一位置环，参考速度取负映射到forward-positive速度域并作前馈；禁用旧positionLean的额外倾角P，避免双位置控制。成功后保持**原goal**，取消/故障才捕获当前位置。相同id重发不重复累加目标。
5. 到位用连续两段1秒位置统计窗：均值误差≤5count（约0.46mm），窗内净位移≤10count（约0.93mm），峰峰差≤60count（约5.56mm）。不以瞬时融合速度作到位依据。这是到位条件，不是已测得精度；持续摆动或到不了应超时，不能报假成功。
6. 位置模式中**J仅抑制近零测速的阻尼项，保留小位置/目标修正**，定距和之后的驻车规则一致，避免原来J/X/M组合约2.5mm才突然开始拉回。关闭X仍用旧速度误差死区。没有调高P/D/N、增加积分器或更改上电使能。
7. **面板整理**：运动/参数/记录诊断三个页签。主运动已由按住SP速度切成点击定距，默认10mm、范围0.5～18mm，显示已走距离、目标与实际位置曲线，可切姿态图。必须DIST=1、X开启、实时遥测且同步车端id才启用；旧速度固件按钮禁用。心跳100ms，停止/失焦/断线/页签/请求拒绝及2s ACK超时撤销；排队写入读取最新状态，避免停止后发出旧非零请求。左右转向仍V。修复Qt5在中文路径下损坏的插件路径。

生产文件重点：

- `software/firmware/src/control/{attitude.cpp,attitude.h,cascade.cpp}`
- `software/firmware/src/remote/{position_jog.h,position_jog.cpp,remote_control.cpp}`
- `software/firmware/src/panel/cmd.cpp`、`src/main.cpp`、`src/core/{cfg.h,state.h}`
- `software/ble-panel/ble_tune_panel.py`、README及对应回归

符号请按实际代码/计数核对，别信遗留“向前为正”注释：位置和原vehicleSpeed沿用同一legacy方向（实测+pos=后退），cascade内部速度目标正=前进；位置/原速度需要转换。SP接口正=后退；定距delta正=+pos后退。10.8count/mm，1count/50ms≈1.852mm/s，pos100转mm要**除1080**。禁止把pos100直接当毫米或用1Hz速度均值认定方向故障。

## 最近实车数据（全部早于定距版烧录）

`docs/validation/recordings/ble_tune_log_20261126_213010_439_p32856.csv` 与同名 `.fast.csv`：119个D / 475个G，约118s；D1Hz、G4Hz，内部控制400/100Hz。

当时面板实际回显：P600 D2 **O0.5 L10000** K0.1 I0 N0.8 J0.5 X0.02 Y2 M2。这些不是今天烧录后的已知RAM参数；源码WSC默认P600 D2 O0 L1750，SAVE可能覆盖默认，RAM未SAVE也可能复位丢失。**先在面板回读，不要DEF或下发全部覆盖用户值。**

- 10～85s无速度指令段位置峰峰差约18.1mm、pitch峰峰差1.99°；不能称已稳定。
- CSV没有直接SP列，但由位置目标速度减去X/Y/M位置trim可反推内部指令聚在0、±4.32count/50ms，符合当时8mm/s按钮。target达到O±0.8°，指令和角度通路不是零。
- 101～107s后退段位置拟合约+0.63mm/s，约54% G采样target=O+0.8；107～110s前进约−2.39mm/s。摆动影响端点，不能当精确距离；也不能仅据此认定角度小/测速坏/静摩擦或内环增益是唯一根因。
- 当前最新定距版本没有新实车验收CSV；请看目录是否已出现用户新录制再分析，别把旧数据当新固件结果。

## 检查和待审重点

已经通过：实际解析器/轨迹/remote/cascade联合主机检查、原WSC不支持定距的拒绝检查、驻车17/17、方向与总倾角10/10、面板协议/图表/取消/CSV/保存回归，wsc编译。**理想跟随器只验逻辑，不是平衡车物理模型**。

脚本：`software/firmware/test/run_{distance,parking_hold,motion_direction,attitude_guard}_regressions.py`，`software/ble-panel/test_distance_controls.py`、`test_param_persist.py`。Python使用 `.platformio/penv/Scripts/python.exe`，面板用自身 `.venv/Scripts/python.exe`。离屏Qt测试设置MPLCONFIGDIR到项目tmp，测试禁用BLE。

请独立审查并继续做，优先：

1. 仔细审查定距参考速度前馈、符号、J新语义、到位后驻车及取消/故障交接，是否有实车逻辑缺陷。
2. 位置反馈系数/领先约束可能在静摩擦前耗尽驱动力，12s超时与严格到位判据可能不足以让当前18mm摆动下的实车到位；这是待分析点，不能用理想跟随器通过来排除。
3. 保留位置控制的前提下分析摆动主因（直立PD、速度滤波延迟、角度限幅、摩擦、目标连续性）；不要盲目增加N、乱翻符号、又叠一套环。是否需要改增益应有依据与最小验证。
4. 姿态层仍有未修的可疑点：dynamicR创新比仍比较长期 `gyroIntegAngle`，该角不是独立真值且不被acc校正；旧记录它可到45°～61°、R几乎恒最大。请单独审查，不要把位置漂移直接等同姿态漂移。
5. 先交代已验证、推断、缺失证据、可做的最小修正与验证步骤；可继续低风险代码/离线验证，实车与烧录按用户明确指示推进。完整记录见 `docs/validation/DISTANCE-POSITION-20261126.md`、各阶段报告及归档changes.patch。

## 发送状态

2026-11-27：桥接 delegate_task 明确返回接收端离线，未接受请求。随后通过 DSH Launcher 中同名、同一现有会话的界面发送交接摘要和本文件路径；观察到用户消息已进入会话、输入框清空且 DSH 开始处理。没有重复经桥接发送，也未修改 DSH 配置。后续由 DSH 在该会话继续分析与推进。
