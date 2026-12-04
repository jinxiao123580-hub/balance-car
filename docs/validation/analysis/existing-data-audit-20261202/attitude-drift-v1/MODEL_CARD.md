# 稳定姿态条件回放模型卡

用途：用250ms记录输入复现日志融合俯仰；没有外部真值校验。未批准用于实机调参，未辨识质量/惯量。

- target：旧验证集最优族，额外需要控制器目标角。
- servo_error：目标+STEP的稳定跟踪误差候选；新留出长段更好，仍低估部分振幅。
- step：只用STEP，数学稳定但新工况偏差明显，保留失败证据。
- 固定初态后自由递推，无后续实测theta校正。未来目标/STEP是给定条件，不能直接视为完整自主机器人模型。
- 接口输入输出弧度，theta与reference都减O；内部系数使用角度，u按0.05名义m/s归一化；dt=0.25s。
- 初始API所需历史比评分共同历史短，报告仍统一预留12点历史，未通过改变起点获取收益。
- 不跨参数切换、缺口、重启继续递推；不生成未观测噪声的“真实姿态”。
- 模型锁、全部候选、全部窗和长段、失败短段、未来输入保持消融见本目录JSON；完整说明见REPORT.md。

```python
from bounded_pitch import BoundedPitch
m = BoundedPitch('selected-models.json', family='servo_error')
# 所有角度先转rad并减O；这里的历史索引相对当前i。
m.reset(theta_i_minus_1, theta_i, u_i_minus_1,
        r_i_minus_2, r_i_minus_1)
theta_i_plus_1 = m.step(u_i, r_i)
```

旧目标或外环配置不匹配时，不能直接复用记录中间产生的参考角。模型不替代车体刚体方程、控制器或IMU观测模型。
