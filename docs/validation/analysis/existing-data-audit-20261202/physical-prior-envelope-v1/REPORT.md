# 物理先验传入完整估计与控制闭环的敏感性检查

固定方案共416个案例，276个完成5秒，140个越过12°模型适用边界。26组有标签的物理情景对应25组不同动力学参数，重复情景不算独立试验。

相对于部件中心情景，单项部件端点导致10组完成/越界判定改变；在同一物理与执行器假设下，理想反馈与固件估计器之间有68组判定改变。因此先验和观测链会实质改变该有限时域仿真的结论。

来源为此前参数审计保存的12类部件端点（质量变化同时改变一阶矩和惯量），另保留部件中心和当前部署代表点。没有将各参数分位数任意拼成一辆车，也没有用结果反调物理参数。

两个控制器分别为页面默认P50 D1和已有软件测试用P80 D5。其余参数沿用冻结默认值。P80 D5不是实车参数建议。每组比较400Hz真实估计器移植与理想俯仰/编码器反馈；后者属于特权观测。执行器时间常数15/35/80ms和阻尼0.5/3均为旧工程假设。

| 控制器 | 反馈 | 执行器情景 | 完成5秒/标签数 | 越界时刻范围(s) |
|---|---|---|---|---|
| display_default | 理想反馈 | nominal_assumption | 0/26 | 0.7250–0.7625 |
| display_default | 理想反馈 | fast_actuator | 26/26 | — |
| display_default | 理想反馈 | slow_actuator | 0/26 | 0.5375–0.5650 |
| display_default | 理想反馈 | low_damping | 0/26 | 0.4475–0.5925 |
| display_default | 固件估计器 | nominal_assumption | 26/26 | — |
| display_default | 固件估计器 | fast_actuator | 26/26 | — |
| display_default | 固件估计器 | slow_actuator | 0/26 | 1.5625–2.0825 |
| display_default | 固件估计器 | low_damping | 16/26 | 4.6525–4.9850 |
| existing_test_fixture | 理想反馈 | nominal_assumption | 26/26 | — |
| existing_test_fixture | 理想反馈 | fast_actuator | 26/26 | — |
| existing_test_fixture | 理想反馈 | slow_actuator | 0/26 | 4.1200–4.9875 |
| existing_test_fixture | 理想反馈 | low_damping | 26/26 | — |
| existing_test_fixture | 固件估计器 | nominal_assumption | 26/26 | — |
| existing_test_fixture | 固件估计器 | fast_actuator | 26/26 | — |
| existing_test_fixture | 固件估计器 | slow_actuator | 26/26 | — |
| existing_test_fixture | 固件估计器 | low_damping | 26/26 | — |

图中颜色为在模型区域内实际运行的秒数。所有越界案例及首个越界真值样本保存在压缩轨迹中，未将截断轨迹补成完成案例。终止点没有再次运行估计器。

5秒仅覆盖短时保持，Fusion包含3秒启动增益阶段；不代表稳态、长时鲁棒性或闭环稳定性证明。只做单项端点，未覆盖联合参数极值、滑移、失步、接触、电池压降、未记录外力或数字传感器时延。未加噪声是为了隔离本轮因素，不表示实测无噪声。

轮半径端点改变动力学与虚拟IMU的轮轴加速度项；软件仍按10800count/m生成编码器、按0.0000625m/STEP转换命令。本轮因此以这两个距离尺度正确为条件，没有把轮径变化传播成每转编码器/电机实际位移变化。它不是包含距离标定误差的完整机械装配不确定性分析。

results.json的姿态估计RMSE按每个案例自己的有效前缀计算。不同越界时刻的RMSE不能直接排名；summary.json另外提供完成5秒子集的范围，但该子集仍有存活选择偏差。所有计数是所列情景的覆盖统计，不是实车成功概率或置信区间。

此前10Hz物理方程仍不满足几何一致性，质量/重心/惯量尚未被运动数据确认。本轮只扩展假设传播与失败边界，没有解决该辨识问题，没有修改部署先验、控制器或实车。

复现：首次使用physical_prior_envelope.py prepare冻结协议与源码；随后run计算，已有记录只在作业/协议哈希一致时复用。report_physical_prior_envelope.py检查全部冻结输入、416案例覆盖、物理参数自洽、输出限幅和终止样本，再生成本报告和图。不得再次prepare覆盖原实验。

source/保存运行时源码和两份实验脚本，protocol.json保存全部预先固定请求及输入哈希，records/*.json.gz保存每个请求的完整轨迹。仅CPU离线执行，没有新增采集、上传原始日志或车辆操作。
