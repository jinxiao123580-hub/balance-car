# 残差学习的分组留出、适用范围与未覆盖项

本轮补齐了“有残差记录，但残差学习是否跨记录/参数有效还未验证”的环节，并修正无遥测、几何加载和物理终止点的显示缺口。仅用既有冻结数据，无新原始日志上传、无实车操作。学习目标是日志融合角，不是独立无噪声姿态真值；结果均为已探索历史档案的离线证据。

主要发现：target+ridge在capture留出上的平均RMSE为0.66717°，较过去4拍tracking error均值基线0.69577°略好；但日期前推为0.62627°，差于同一基线0.58657°。30s条件递推的宏平均终点RMSE为0.74827°，基线为0.43335°。所有候选均未通过预设推广门槛，没有替换线上冻结模型。

## 先冻结规则，再拟合

使用原生4Hz记录，12行过去历史，严格预测k+1观测。特征只有过去tracking error、倾角/参考变化、当前及过去STEP命令，整体角度原点平移不改变残差特征。目标角/命令在k可用，未来实测角不进入特征。14维特征及5个ridge惩罚值事前固定，均值/标准差只从训练capture拟合，每个capture训练总权重相同；λ只在外层训练集内部再按capture分3折选择。

沿用既有时钟/参数/倒地分段和±1.5s切换警戒。在评分前另加原始参考角±12°适用范围，越界处切断序列、禁止跨越拼接。原始target=342°之类不在本轮学习范围，原审计的失败分数仍保留，不能把换了cohort后的分数声称为原全档案模型改善。排除原因逐项保存于dataset-manifest.json。

最终166个文件/166个capture、396个连续段、48797个一步样本。capture键优先用完整采集时间戳，同名短文件不跨目录合并；未知历史采集独立性不因分组而得到证明。已知基模型fit capture单列，所有servo系模型的解释保留其既有暴露。

外层划分在评分前保存：5个capture折、25个日期留出、22个只用更早日期训练的前推检查、19个按完整参数字段schema隔离且purge测试capture的配置留出。旧P_balanceKp与新P_pitchKp等字段不合并单位，也不把参数数值作为跨版本通用特征；固件版本、接触工况未知仍标未知。

## 一步预测结果

每个capture先算RMSE，再按capture汇总，不能把重叠窗口当独立实机重复次数。last_error为“当前目标＋上一拍tracking error”的强因果基线，error_mean4为过去4个tracking error均值。对比还包含目标、保持、既有servo，以及两种base的普通/稳定约束ridge残差。

| 划分 | 方法 | capture数 | 平均capture RMSE/° | 中位capture RMSE/° |
|---|---|---:|---:|---:|
| capture | target_delay | 166 | 0.89445 | 0.41893 |
| capture | persistence | 166 | 0.71654 | 0.41806 |
| capture | last_error | 166 | 0.72089 | 0.41951 |
| capture | error_mean4 | 166 | 0.69577 | 0.39008 |
| capture | servo | 166 | 0.97466 | 0.57734 |
| capture | target_ridge | 166 | 0.66717 | 0.37477 |
| capture | servo_ridge | 166 | 0.66663 | 0.36882 |
| capture | target_ridge_stable | 166 | 0.66717 | 0.37477 |
| capture | servo_ridge_stable | 166 | 0.66663 | 0.36882 |
| date | target_delay | 161 | 0.89351 | 0.42651 |
| date | persistence | 161 | 0.70088 | 0.42229 |
| date | last_error | 161 | 0.70699 | 0.43471 |
| date | error_mean4 | 161 | 0.68500 | 0.40273 |
| date | servo | 161 | 0.96750 | 0.59468 |
| date | target_ridge | 161 | 0.67591 | 0.38785 |
| date | servo_ridge | 161 | 0.67188 | 0.38647 |
| date | target_ridge_stable | 161 | 0.67591 | 0.38785 |
| date | servo_ridge_stable | 161 | 0.67188 | 0.38647 |
| forward | target_delay | 154 | 0.77282 | 0.39364 |
| forward | persistence | 154 | 0.62656 | 0.38911 |
| forward | last_error | 154 | 0.62494 | 0.40908 |
| forward | error_mean4 | 154 | 0.58657 | 0.38698 |
| forward | servo | 154 | 0.87241 | 0.56391 |
| forward | target_ridge | 154 | 0.62627 | 0.41204 |
| forward | servo_ridge | 154 | 0.62362 | 0.39731 |
| forward | target_ridge_stable | 154 | 0.62662 | 0.41204 |
| forward | servo_ridge_stable | 154 | 0.62076 | 0.39731 |
| configuration | target_delay | 38 | 1.22578 | 0.45762 |
| configuration | persistence | 38 | 0.66756 | 0.42338 |
| configuration | last_error | 38 | 0.64060 | 0.42003 |
| configuration | error_mean4 | 38 | 0.58907 | 0.36395 |
| configuration | servo | 38 | 1.14544 | 0.67581 |
| configuration | target_ridge | 38 | 0.66003 | 0.48402 |
| configuration | servo_ridge | 38 | 0.65723 | 0.48377 |
| configuration | target_ridge_stable | 38 | 0.65242 | 0.48402 |
| configuration | servo_ridge_stable | 38 | 0.64953 | 0.48377 |

冻结servo系模型此前在20261202两次采集中拟合过。尤其在早于该日期的前推表中，它本身含未来拟合信息，不能作为严格历史因果模型；表中的servo数值只供探索性比较。target系残差不使用拟合base，外层capture/date/forward/configuration训练-测试capture严格不重叠。base-fit-captures-excluded.json另外在所有方法的共同子集上排除两次已知base-fit capture，避免不同方法选择不同分母。

当前P_pitchKp字段schema的局部线索：已有OOF预测中有9个capture、8342个样本属于该schema。它们的日期前推target+ridge平均RMSE为0.39816°，过去4拍误差均值基线为0.49341°。这是主结果之后按事前已定义的字段schema汇总的应用诊断，没有重拟合或重新选参；不能把它变成另一次独立测试或掩盖全档案前推/递推退化。当前schema没有满足最小独立capture数的配置留出，因此不能据此宣称换控制增益仍有效；详情单列application-schema-diagnostic.json。

![残差验证](residual-evidence.png)

## 长时递推与稳定性

1/3/10/30/50秒终点检查只在外层capture测试折做，初始12个实测角只使用一次，此后完全喂回模型自己的预测。未来日志参考和命令作为给定条件输入，因此这是条件回放，不是现场能提前知道闭环目标的自由预测，更不是开环物理或控制稳定性证明。不同horizon的capture集合不同，不能把分数变小理解成漂移随时间变好。

稳定候选只按训练拟合的12-lag线性递推极点限制残差幅度α：固定0:.05:1网格上取最大使pole radius<.995的α，没有裁剪预测输出或测试后拉回真值。普通候选的发散也保留。超过事前数值阈值1e6°的窗口记失败，失败capture不从宏平均中悄悄删去。

| horizon/s | 方法 | capture数 | 平均capture终点RMSE/° | 发散窗口 |
|---|---|---:|---:|---:|
| 1.0 | last_error | 166 | 0.72661 | 0 |
| 1.0 | servo | 166 | 1.00872 | 0 |
| 1.0 | target_ridge | 166 | 0.61048 | 0 |
| 1.0 | target_ridge_stable | 166 | 0.61048 | 0 |
| 1.0 | servo_ridge_stable | 166 | 0.61019 | 0 |
| 3.0 | last_error | 166 | 0.69884 | 0 |
| 3.0 | servo | 166 | 0.82272 | 0 |
| 3.0 | target_ridge | 166 | 0.61095 | 0 |
| 3.0 | target_ridge_stable | 166 | 0.61095 | 0 |
| 3.0 | servo_ridge_stable | 166 | 0.61038 | 0 |
| 10.0 | last_error | 138 | 0.58772 | 0 |
| 10.0 | servo | 138 | 0.81480 | 0 |
| 10.0 | target_ridge | 138 | 0.71111 | 0 |
| 10.0 | target_ridge_stable | 138 | 0.71111 | 0 |
| 10.0 | servo_ridge_stable | 138 | 0.70808 | 0 |
| 30.0 | last_error | 74 | 0.46927 | 0 |
| 30.0 | servo | 74 | 0.64732 | 0 |
| 30.0 | target_ridge | 74 | 0.74827 | 0 |
| 30.0 | target_ridge_stable | 74 | 0.74827 | 0 |
| 30.0 | servo_ridge_stable | 74 | 0.74521 | 0 |
| 50.0 | last_error | 40 | 0.43654 | 0 |
| 50.0 | servo | 40 | 0.59354 | 0 |
| 50.0 | target_ridge | 40 | 0.65740 | 0 |
| 50.0 | target_ridge_stable | 40 | 0.65740 | 0 |
| 50.0 | servo_ridge_stable | 40 | 0.65907 | 0 |

## 推广判定

事前门槛包括capture和日期前推的均值/中位误差同时优于两项强基线、至少两次前推日期和三项可比当前schema配置留出、30s无发散且宏平均退化不超过5%。本轮满足最小capture数的当前P_pitchKp schema配置留出数为0。servo系在历史前推中含未来fit的限制单列，不能靠其他指标抵消。

- target_ridge：未通过：forward_mean_better_than_last_error, forward_median_better_than_last_error, forward_mean_better_than_error_mean4, forward_median_better_than_error_mean4, three_current_schema_configuration_holdouts, 30s_no_more_than_5percent_degradation
- servo_ridge：未通过：forward_mean_better_than_error_mean4, forward_median_better_than_error_mean4, three_current_schema_configuration_holdouts, 30s_no_more_than_5percent_degradation, base_has_no_future_fit_for_chronological_test
- target_ridge_stable：未通过：forward_mean_better_than_last_error, forward_median_better_than_last_error, forward_mean_better_than_error_mean4, forward_median_better_than_error_mean4, three_current_schema_configuration_holdouts, 30s_no_more_than_5percent_degradation
- servo_ridge_stable：未通过：forward_mean_better_than_error_mean4, forward_median_better_than_error_mean4, three_current_schema_configuration_holdouts, 30s_no_more_than_5percent_degradation, base_has_no_future_fit_for_chronological_test

research-candidates.json是全档案重新拟合的研究候选，明确approved_for_live_model=false、approved_for_hardware=false；线上只读模型仍保持原冻结版本，也没有自动补偿或下发控制。即使某个内部数值门槛通过，这批记录已经被探索过，仍没有新的独立实机确认，不能把本轮分数写成已消除传感器真实噪声或已验证仿真到实机迁移。

## 空白项清单与处置

- 已补：残差学习的因果时序、训练内归一化/选参、整capture/日期/配置留出、长时递推和失败保留。
- 已补：无遥测时姿态和残差画布解释等待原因；几何加载失败不静默留白；纯仿真徽标不再被隐藏实时视图覆盖；越出物理范围的终止点估计值为缺测，不沿用上一拍或补0。
- 已补：实时页面增加上一拍已生成的过去4拍tracking error均值参考及严格配对的窗口RMSE；所有已回显参数（含MS等）改变时重置比较分段。它是无训练的只读参考，不启用本轮未过门槛的学习模型，也不下发控制。
- 仍未知：质量/COM/惯量的独立真实值、执行器时延/失步/扭矩和轮地摩擦。现有信号可辨识性限制仍在，不能用本轮残差系数冒充物理参数。
- 仍未实测：400Hz同步六轴原始流、BMI270滤波/时延/量化及启动校准过程。之前402CSV未包含完整六轴，不能用低频融合角还原。
- 当前范围外：偏航接触/侧向动力学、新板EN/电源锁存和实车蓝牙在线验收。已有默认板逻辑核对与假设仿真不替代这些验证；未操作硬件。

## 复现与检查

协议、冻结源、输入哈希、split-plan、逐fold模型/λ/指标、每行OOF预测、条件递推失败及最终研究候选全部归档。源代码只读哈希检查与5项科学检查覆盖持出值不能改变选参/缩放/拟合、共同角度原点不变性、capture/日期/配置purge以及稳定递推。两项终止点、4项实时基线科学检查、17项隔离API检查和JS语法检查通过。NumPy数组键与file参数同名导致的首次序列化错误发生在任何拟合前，已留存旧实现与修正说明，没有改变协议或分组。

在项目根目录可先检查冻结数据复现，再完整重跑到一个新的项目内目录，保留已完成结果：

```powershell
python software/system-identification/reproduce_residual_study.py --data-only --output docs/validation/analysis/existing-data-audit-20261202/residual-reproduction-data
python software/system-identification/reproduce_residual_study.py --output docs/validation/analysis/existing-data-audit-20261202/residual-reproduction-full
python -m unittest discover -s software/system-identification -p test_residual_baseline.py -v
python -m unittest discover -s software/live-simulation -p test_display_boundaries.py -v
```

复现器加载本次冻结源，而不是随后变动的工作区实现；需要保留credibility-audit-v1/input及模型。数据复现检查目录另存，不删除任何历史输入或结果。
