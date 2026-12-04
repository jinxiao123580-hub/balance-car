# 平衡车系统辨识与几何先验

## 当前入口与证据范围

实时影子、残差导出和不接实机的物理闭环预跑使用 `software/live-simulation/README.md`；最新范围为 `input-contract-v1/REPORT.md`。研究索引及逐项证据审计在 `goal-evidence-audit-v1/REPORT.md`，持续缺口台账为 `MODELING-GAPS.md`。这些产物目录均相对 `docs/validation/analysis/existing-data-audit-20261202/`。

| 检查 | 产物目录 | 已有证据支持的结论 |
|---|---|---|
| 数据来源、节拍、排除与重复内容 | `credibility-audit-v1` | 402份冻结CSV、370份唯一内容；当前原文件哈希也已重新核对 |
| 原始角度残差基线与分组留出 | `residual-learning-v1` | 48797行、166条capture、71组嵌套留出；四学习候选均未通过推广门槛 |
| 额外回报角速度/加速度派生角 | `richer-observation-audit-v1`、`joint-observation-learning-v1` | 联合历史输入仅33条旧capture；当前字段结构覆盖0；新增候选未通过前向/长时门槛 |
| 初始水平记忆与因果局部上下文 | `initial-level-memory-v1`、`context-level-learning-v1` | 局部上下文改善旧全局模型，但未稳定胜过过去误差强基线；没有识别出真实IMU零偏 |
| 相同记录上的长时误差 | `matched-horizon-v2` | 同一批811个窗口、40条记录比较六时域；50秒context平均误差约0.383°，冻结均值基线约0.369° |
| 未来输入可用性 | `future-input-availability-v1` | 581040端点；未来输入均保持时同批50秒误差约0.613°，不能把原未来参考已知的分数当自主闭环精度 |
| 参数与噪声的物理可辨识性 | `physical-identifiability-v1`、`observer-replay-v1` | 30项参数/15项部件账本；质量、COM、惯量与真实六轴噪声仍未单独确认 |
| 当前参数配置支持 | `goal-evidence-audit-v1/current-schema-coverage.json` | 9条当前字段记录分为两种完整结构；purge测试capture后均达不到既定5条训练记录门槛，合格跨参数留出为0 |

目前部署仍使用原冻结250ms姿态模型和独立轮积分组件。实时一步预测使用上一拍已知输入；连续姿态仅在初始化/分段重置，但目标/STEP来自每拍到达的遥测。纯仿真另运行物理先验和控制器，质量/惯量、执行器与接触假设尚未实车标定。历史残差候选未自动接入在线补偿。

## 复现最近五项冻结研究

在项目根目录使用下列入口；输出必须是 `docs/validation/analysis/existing-data-audit-20261202/reproductions/` 内一个尚不存在的子目录。已有目录和原归档会被拒绝，失败的部分输出也保留。

```powershell
python software/system-identification/reproduce_frozen_study.py --list
python software/system-identification/reproduce_frozen_study.py --study context-level-learning-v1 --output docs/validation/analysis/existing-data-audit-20261202/reproductions/your-new-context-check
```

`--list`列出的joint、initial-level-memory、context、matched-horizon-v2和future-input五项均已实际完整重跑。入口从各自归档加载原字节源码、协议、划分和权重，只显式绑定项目/输入/新输出路径，解决归档目录层级改变的问题；不修改原实验。对会训练的两项重新拟合全部278模型，对不拟合的三项重放固定模型，再核对每折模型、指标及所有NPZ数组值/类型/形状。耗时和ZIP时间戳不参与相等检查。

五次验证回执位于 `reproductions/*-check1/reproduction-verification.json`，汇总见 `goal-evidence-audit-v1/reproduction-summary.json`。本轮Windows/Python3.14.6/NumPy2.5.2下全部逐值相同；这不等于其他版本下保证逐位一致，也不构成新的独立实车确认。当前固件、BLE面板、生产服务与原始CSV不会被该复现入口操作。

## 早期研究与模型来源

新CSV阶段入口：`docs/validation/analysis/existing-data-audit-20261202/new-recordings-v1/REPORT.md`。新增4Hz数据已经用于旧模型迁移验证、当前工况分块/分组更新及冻结后新增epoch验证。轮积分组件gain≈0.92955有条件运动预测价值，ARX长时漂移仍未通过，未替换真实物理模型。

带噪状态/参数估计实验：`docs/validation/analysis/existing-data-audit-20261202/noise-aware-v1/REPORT.md`。已知真值合成检查通过，真实整文件留出没有改善原经验基线，噪声矩校正没有修复物理符号问题。含因果滤波、离线平滑、810情景敏感性及22项科学检查；没有将离线平滑当作真实轨迹。

物理参数审计入口：`docs/validation/analysis/existing-data-audit-20261202/physical-identifiability-v1/REPORT.md`；详细参数表为同目录`PARAMETERS.md`。仅现有资料形成30项参数和15项部件账本；检查结构补偿、剖面损失、整文件留出与区间平均观测。物理辨识仍未通过；18项程序检查通过。

早期10Hz已有数据实验：`docs/validation/analysis/existing-data-audit-20261202/grouped-10hz-v3/MODEL_CARD.md`。全量历史审计、10Hz整文件交叉验证和角度基准研究已在本机完成；不需要补采才能继续。局部运动预测有改善，姿态预测尚未稳定优于简单基线。100ms接口`grouped_model.py`与此前250ms接口`sampled_model.py`的角度定义不同，模型卡中已明确。

本模块只处理文件和离线仿真，不导入串口、蓝牙或机器人控制库。已有用户修改的固件、蓝牙面板与ROS代码保持原状。

## 项目与执行目录

- 本机主项目总库入口：`D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase`。当前工作区C盘入口与它为同一工作树，未另建副本。
- slave：`jx@100.72.186.31:/home/jx/engineering-projects/balance-car/simulation/data-identification`。
- slave已有环境：`/home/jx/circuit-sim/venv/bin/python`，Python3.10.12、NumPy2.2.6、SciPy1.15.3、Matplotlib3.10.9；原有工具链未重装或搬迁。
- 本机产物：`docs/validation/analysis/data-identification-20261201/`。

首批5份2026-12-01快速CSV已获明确上传授权，8文件初始快照传输后哈希全部一致，首轮在slave实际运行完成。后续CAD派生参数等材料同步需以当前扩展授权结果为准；本机探索产物用`local`标识，不冒充slave结果。

2026-12-02更新：20文件扩展包已经用户明确批准并成功部署，五组后续实验在slave全部完成，7项检查通过。取回结果、执行凭据与本机/从机数值核对已归档。可直接复用的模型与离线接口见产物目录`sampled-model-bundle/MODEL_CARD.md`；slave当前入口为项目根目录RESULTS.md。

## 程序

| 文件 | 用途 |
|---|---|
| identify.py | 固定分组、质量门、线性/非线性岭回归、名义灰箱、自由预测误差与图表 |
| geometry_prior.py | 只读解析指定GLB的节点、坐标、闭合性、体积和几何中心 |
| vehicle_model.py | 几何/商品资料工程先验、非线性平面动力学、采样信息损失对照实验 |
| prior_check.py | 在几何先验约束下拟合并保留碰边界、预测失败的结果 |
| diagnose_logs.py | 本机D/G帧按单调毫秒时钟epoch配对，标记固定配置cohort |
| weak_form.py | 不对测量求导的积分方程一致性检查；不是完整WENDy |
| delay_study.py | 延迟ARX、完整上电周期分组、报告速度/位置差分观测对照 |
| observation_audit.py | 仅本机慢帧：融合角、400Hz累计gyro及1Hz瞬时gyro的观测一致性检查 |
| sampled_model.py | 本机便携逐步经验模型接口，导出值与slave所选模型一致 |
| verify_results.py | 本机/从机结果数值复现审计，保留严格容差差异 |
| deploy.py | 明确的最小输入包、SSH部署、哈希核验、slave执行与产物取回 |
| test_identify.py | 已知系统恢复、时间因果性、重置/坏行边界及动力学线性化检查 |
| audit_existing_data.py | 审计已有日志采样率、字段、内容去重和候选数据 |
| historical_10hz_study.py | 历史10Hz数据解析、整文件初步分组及自由递推 |
| grouped_existing_study.py | 共同评估起点、整捕获分组验证、基准修正与瞬态加权对照 |
| grouped_model.py | 仅NumPy的100ms逐步经验模型接口 |
| report_grouped_study.py | 源数据完整性、最差捕获复现、诊断图和接口示例 |
| test_grouped_existing.py | 统一预测目标、平移等变性、独立激励恢复及接口一致性 |
| physical_identifiability.py | 逐部件证据账本、质量尺度/参数补偿、10Hz组合系数与执行器剖面 |
| report_physical_identifiability.py | 30项参数表、诊断图、源文件映射和实际科学检查归档 |
| test_physical_identifiability.py | 非线性不变性、可辨识/补偿剖面、偏置消除及亚采样周期执行器恢复 |
| noise_state_space.py | 原始位置/融合角观测的两状态滤波、RTS平滑与创新目标参数拟合 |
| noise_weak_form.py | 线性弱积分方程的独立/AR1测量噪声矩校正，非完整WENDy |
| noise_study.py | 已知真值检查及相同整文件留出比较 |
| noise_assumption_sensitivity.py | 810种事后噪声假设情景，保留无效和失败校正 |
| report_noise_study.py | 诊断图、条件重建示例及实际科学检查归档 |
| test_noise_models.py | 差分噪声、因果前缀、RTS未来依赖与噪声校正恢复 |
| new_recordings_study.py | 冻结新CSV、因果元数据配对、旧模型首次迁移及固定结构更新 |
| new_context_update.py | 带时间间隔的当前工况分块探索 |
| new_jog_group_validation.py | 按记录jog序号整组留出的内层选参比较 |
| new_kinematic_component.py | 训练积分窗拟合名义轮运动增益，保留被拒的耦合姿态试验 |
| new_continuation_validation.py | 锁模型后一次有界冻结活跃日志追加部分，不重拟合 |
| report_new_recordings.py | 新数据诊断图、长回放、接口一致性与实际检查归档 |
| test_new_recordings.py | 参数警戒、时间缺口、共同预测起点、已知增益与时钟重置边界 |
| attitude_drift_model.py | 稳定AR2、跟踪误差状态、多时间长度训练及分输入层基线 |
| attitude_drift_study.py | 旧训练/验证集选择后锁模型，再评分冻结11:12/14:45记录 |
| bounded_pitch.py | 只依赖标准库的250ms逐步姿态回放，外部SI单位 |
| report_attitude_drift.py | 长时/瞬态图、未来输入保持消融、整段接口核对及检查归档 |
| test_attitude_drift.py | 极点约束、独立激励恢复、误差状态时序与未来实测角隔离 |
| new_attitude_csv_validation.py | 锁定旧模型后直接测试新增CSV，完整段/分时长/强基线/接口及哈希核对 |

当前部署姿态模型的早期来源见 `docs/validation/analysis/existing-data-audit-20261202/attitude-drift-v1/REPORT.md`，后续长时与分组验证见本文顶部。新增目标角条件后长段回放更准确；只给STEP的模型仍有明显偏差。模型不是开环车体动力学或IMU真值重建，不能凭其直接优化实机增益。独立接口、冻结系数、模型卡与原有独立轮积分组件均在该产物目录，旧失败模型保留。

## 本机复现

在主项目根目录执行：

```powershell
python -m unittest discover -s software/system-identification -p 'test_*.py' -v
python software/system-identification/diagnose_logs.py --data docs/validation/recordings --output docs/validation/analysis/data-identification-20261201/quality-cohorts.json
python software/system-identification/identify.py --data docs/validation/recordings --output docs/validation/analysis/data-identification-20261201/reproduction --exclude 143242 --cohorts docs/validation/analysis/data-identification-20261201/quality-cohorts.json --center-o --starts 8
```

每次实验使用独立输出目录，不覆盖首轮结果。首次固定holdout的输入及源码快照已冻结为`docs/validation/analysis/data-identification-20261201/baseline-v1/reproduction-source-and-input.tar.gz`，其中identify.py哈希与首轮结果一致；原始CSV哈希在同目录data-audit.json中。模块tmp/input-snapshot.tar.gz是待部署的最新包，不能当作首轮快照。代码经过后续扩展时不能假称当前源文件哈希等于首轮哈希。

slave执行首轮的命令：

```bash
cd /home/jx/engineering-projects/balance-car/simulation/data-identification
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 /home/jx/circuit-sim/venv/bin/python src/identify.py --data data/raw --output outputs/new-experiment --starts 5
```

初始slave版本是最小3脚本，最新版本有更多方法；不要在尚未同步的新模块上使用上述本机扩展选项。

## 动力学坐标与假设

X为轮轴，q=rφ表示轮子相对车体转角转换的长度；轮轴地面位移为`x=q+rθ`。俯仰θ以当前物理平衡点附近为零。控制器O与真实竖直偏差尚未由外部测量区分。

设`M_e = m_body + 2*m_wheel + 2*J_wheel/r²`，`H = m_body*h`，`I_a`为车体绕轮轴的俯仰惯量。简化刚体、无侧向运动、无明显打滑，执行器以一阶速度跟踪施加q加速度：

```text
q_ddot = (command_velocity - q_dot) / tau
D(theta) = I_a + 2*r*H*cos(theta) + r²*M_e
theta_ddot = [g*H*sin(theta) + r*H*sin(theta)*theta_dot²
               - (H*cos(theta)+r*M_e)*q_ddot] / D(theta)
             - effective_damping*theta_dot
```

这是把双自由度无滑动拉格朗日方程转换到相对轮角坐标后，使用有效速度执行器的近似。tau与阻尼是尚未辨识的有效参数；参考35ms与3/s只用于合成对照。模型未覆盖有限驱动转矩、失步、轮胎变形、地面滑移、柔性支架、传感器偏差漂移和人工接触；不能以其稳定LQR仿真证明当前实车控制器稳定。

小角度线性化给出重力组合系数`a=gH/D(0)`、加速度耦合`c=(H+rM_e)/D(0)`。质量、重心和惯量不是凭日志已被分别辨识。先验蒙特卡洛是工程情景分析，不是后验概率；详情与未知项见`physical-priors.json`。

## 数据和验证限制

首轮按整份CSV作3/1/1分组；快帧每250ms，未跨重置、丢帧、坏行或倒地片段插值。模型每个窗口只用两个初始状态，后续递推；未来实测电机命令作为给定输入重放，因此它是**条件预测**，不是自主闭环数字孪生。

初始测试已用于了解问题，此后cohort、几何约束和弱形式实验均为探索性。真正确认需要未来完整独立实车试验。误差中的mm、mm/s使用当前固件名义10800count/m和0.0625mm/STEP，尚未完成实际长度标定。

报告必须同时保留保持当前状态、训练均值和执行器理想跟踪等简单基线，防止把输出回到均值误称为学到了动力学。弱形式检验使用实测q与θ共同构造方程残差，不能与自由预测RMSE混为同一指标。

研究来源见`docs/research/DATA-DRIVEN-MODELING-20261201.md`；补采方案见产物目录`NEXT-CAPTURE.md`。
