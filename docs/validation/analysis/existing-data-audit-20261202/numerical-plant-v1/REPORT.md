# 物理积分与浮点边界的数值检查

固定7种请求、两种精度边界×1/2/4/8个物理RK4子步，共56请求、224执行器案例。192个完成时域，32个越过12°模型区域。控制/姿态更新始终400Hz、外环100Hz，未靠增加传感或控制更新频率提高结果。

检查动机：此前实现中Fusion的F单精度包装值随控制输出进入物理积分，使车体状态也变成F；理想反馈没有这种传播。边界变体只把控制返回字典中float子类转换为普通float，逐值核对完全相同，控制器/Fusion内部的单精度运算、计数和状态不变。不是把实车固件改成双精度。

以普通float边界/8子步作为数值比较参考，预先固定的默认1子步工程检查通过28/28，未通过0；阈值为共同保存样本上最大倾角差0.05°、物理共模轮位移差0.1mm及完成/越界状态一致。它们是本轮数值检查目标，不是数据推导的误差置信界，也不是实车稳定性标准。

相同步长下，旧F传播与隔离边界之间，最大共同前缀倾角差0.00909923°、位置差0.0136943mm，完成/越界判定改变0组。完整比较保存于precision-comparisons.json。

| 请求 | 执行器 | 1子步对8子步倾角差(°) | 共模位置差(mm) | 比较到(s) | 状态相同 |
|---|---|---|---|---|---|
| display_failure | nominal_assumption | 1.64213e-05 | 2.21817e-05 | 0.7250 | True |
| display_failure | fast_actuator | 3.11757e-06 | 3.88471e-06 | 2.0000 | True |
| display_failure | slow_actuator | 1.40545e-06 | 1.52109e-06 | 0.5500 | True |
| display_failure | low_damping | 4.34743e-06 | 5.56523e-06 | 0.4500 | True |
| fixture_ideal_hold | nominal_assumption | 2.33759e-07 | 4.0058e-07 | 10.0000 | True |
| fixture_ideal_hold | fast_actuator | 2.21357e-06 | 8.71878e-06 | 10.0000 | True |
| fixture_ideal_hold | slow_actuator | 3.00287e-05 | 4.58822e-05 | 4.4250 | True |
| fixture_ideal_hold | low_damping | 2.08565e-07 | 2.13913e-07 | 10.0000 | True |
| fixture_fusion_hold | nominal_assumption | 0.00219758 | 0.0042907 | 10.0000 | True |
| fixture_fusion_hold | fast_actuator | 0.00366034 | 0.00613421 | 10.0000 | True |
| fixture_fusion_hold | slow_actuator | 0.00551645 | 0.00614747 | 10.0000 | True |
| fixture_fusion_hold | low_damping | 4.8255e-07 | 0.000124567 | 10.0000 | True |
| fixture_fusion_jog | nominal_assumption | 0.00227777 | 0.00322779 | 10.0000 | True |
| fixture_fusion_jog | fast_actuator | 0.00245223 | 0.00309422 | 10.0000 | True |
| fixture_fusion_jog | slow_actuator | 7.53692e-07 | 0.000100729 | 10.0000 | True |
| fixture_fusion_jog | low_damping | 0.00238598 | 0.00525704 | 10.0000 | True |
| fixture_fusion_scaled_speed | nominal_assumption | 0.0025171 | 0.00315354 | 10.0000 | True |
| fixture_fusion_scaled_speed | fast_actuator | 0.00234721 | 0.00327827 | 10.0000 | True |
| fixture_fusion_scaled_speed | slow_actuator | 1.42615e-07 | 4.37491e-06 | 10.0000 | True |
| fixture_fusion_scaled_speed | low_damping | 6.39365e-07 | 0.000385917 | 10.0000 | True |
| fixture_fusion_turn | nominal_assumption | 2.28598e-07 | 1.85984e-05 | 5.0000 | True |
| fixture_fusion_turn | fast_actuator | 1.18164e-06 | 9.56437e-05 | 5.0000 | True |
| fixture_fusion_turn | slow_actuator | 5.5961e-07 | 1.2867e-05 | 5.0000 | True |
| fixture_fusion_turn | low_damping | 2.97237e-07 | 2.64757e-06 | 5.0000 | True |
| fixture_fusion_bias | nominal_assumption | 0.00288455 | 0.00820684 | 20.0000 | True |
| fixture_fusion_bias | fast_actuator | 0.00298984 | 0.00532646 | 20.0000 | True |
| fixture_fusion_bias | slow_actuator | 0.0102064 | 0.0135566 | 20.0000 | True |
| fixture_fusion_bias | low_damping | 0.00417998 | 0.00485633 | 20.0000 | True |

补充求解器单步验证（在主协议后单独固定）：72组状态/输入/时间常数组合，在2.5ms命令保持内与DOP853参考比较，轮速/位置参考另与精确一阶解析解核对。1子步最大倾角差约7.585e-07°，8子步约1.639e-10°；位置差约7.819e-10m降至1.69e-13m。该局部检查不等于整个闭环的误差界，独立协议和全部288个比较保存在solver-check/。

比较使用两轨迹共同保存的有效时间点，主要间隔25ms，额外事件点只有两边都有时才参加；不是全400Hz误差或完整未截断轨迹误差。首个越界真值样本保留在原记录，但不参加有效区域误差。不同终止时刻、任务状态及完整事件序列是否相同另列，没有截断后补齐或丢弃失败。

更细积分也可能通过编码器量化、单精度姿态估计及控制器离散分支改变后续反馈，因此不能把8子步结果当成唯一真实轨迹。不同子步误差未必严格单调。误差小只能支持所列先验与工况下的数值敏感性结论，不能确认质量、COM、惯量、真实摩擦或传感噪声。

pre-implementation-plan.json在比较前固定当前运行时、请求、阈值和方法；protocol.json固定运行脚本，baseline-runtime/保存实际计算源码。records/保存所有轨迹、精度类型计数、物理子步数和每2.5ms命令保持周期。所有普通float边界记录的物理状态类型均为float；原控制输出的数值转换核验全部通过。

本阶段的比较先离线执行，没有增加原始数据、操作实车或启用学习模型。修复或部署另行保存验收记录，不能把本报告的未通过数值门槛改写为通过。数值误差修复也不能替代真实10Hz数据中尚未通过的物理方程一致性检查。

复现：numerical_plant_study.py freeze固定协议，run计算/按同一协议哈希复用已完成记录；report_numerical_plant.py只计算数值差异和绘图，不拟合参数或选择更有利的控制增益。
