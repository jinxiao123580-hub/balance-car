# 振动下姿态失准：其他项目的实际处理方式

> 后续：用户授权的姿态层最小修正及验证见 [实施记录](../validation/IMU-MINIMAL-FIX-20261126.md)。下文“当前修复”指调研时的修改前快照。

调研日期：2026-11-26，Asia/Shanghai。范围：公开原始源码、原厂资料、官方工程文档；对照当前工程实现和既有日志。本轮不连接车、不修改固件/面板、不改参数、不烧录。

## 结论与证据边界

其他项目确实遇到“机体已倾斜，估计仍接近水平”的问题。ArduPilot 官方把类似症状称为 The Leans，并指出加速度混叠是常见原因。它不是本车机械结构独有的问题，也不能仅凭症状或一个 bias 数值判断唯一根因。

没有证据支持“DMP 不会受零偏与加速度污染影响”“Kalman 比互补滤波更高级所以才会出事”的比较。可靠的区别是各实现怎样标定、处理不可信测量、限制估计更新，以及恢复长期失准。

## 一手实现对照

| 项目 | 已核实的实际做法 | 不能据此推出的结论 |
| --- | --- | --- |
| JJRobots B-ROBOT EVO2，步进平衡车 | MPU6050 软件互补滤波；100Hz 下 0.99/0.01 融合；启动取100个样本并检查标准差；运行中慢速修正 gyro offset，先限制参与修正的样本离现有 offset 的距离 | 不估 Kalman bias 状态，不等于没有零偏补偿；简单互补滤波不保证高振动下准确 |
| kamilpinas12，NEMA17/TMC2209 | MPU6050；100样本、每次4ms的陀螺校零，检测到明显运动会重启采集；互补系数0.99；采样间隔大于50ms时直接用加速度角重新同步 | 这是该项目的实现，不能照抄0.99或直接使用坏加速度重置；也没有证明它耐受本车振动 |
| lgitrt/BalancingRobot | 有互补、二状态Kalman、四状态模型估计模式；二状态KF联合检查模长误差、绝对创新和统计创新；拒绝测量仍保留预测协方差；修正太大时增大R而非直接截角度；还考虑轮加速度对测量可信度的影响 | 其不同模式的 bias 处理不能混写成所有模式统一钳位；模型补偿也依赖它自己的动力学和标定 |
| PX4 AttitudeEstimatorQ | 所查版本在未启用加速度补偿时用0.9～1.1g筛选；spinRate<0.175rad/s才更新陀螺偏置；偏置受配置上限约束 | 这是Q互补估计器，不是PX4全部EKF的统一实现；阈值不是本车通用参数 |
| Betaflight | 所查版本以0.9～1.1g筛选平滑后的加速度；20°/s以上停止Mahony积分反馈；具有静稳恢复相关流程 | 它有积分反馈来补偿漂移，不能称“互补滤波没有bias问题” |
| x-io Fusion（Seb Madgwick） | 倾角方向残差超过配置阈值时拒绝加速度；长期拒绝有恢复逻辑；独立的FusionBias仅在满足角速度阈值并持续静止一段时间后慢速更新零偏，源码默认3°/s、3s | 本次main分支默认加速度拒绝/超时设置为0，不能声称装库默认就启用全部保护；恢复时强制重新融合也不是本车可无条件复制的策略 |
| ArduPilot 官方实践 | 对振动、加速度削顶计数和原始IMU频谱分别诊断；文档明确记录The Leans及aliasing；结合安装、振源、传感器滤波处理 | 飞行器的振动阈值不能直接当作步进车的验收线 |
| Bosch BMI270 原厂 | 数据手册列明ODR、带宽、滤波性能模式和延迟；SensorAPI示例显式配置和读取传感器状态 | 软件把角度画平不等于抗混叠；400Hz控制循环不自动证明采样和传感器带宽合适 |

来源：

1. [JJRobots MPU6050 实现](https://github.com/jjrobots/B-ROBOT_EVO2/blob/master/Arduino/BROBOT_EVO2/MPU6050.ino)，重点函数 MPU6050_getAngle、MPU6050_calibrate；[主程序](https://github.com/jjrobots/B-ROBOT_EVO2/blob/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino)。
2. [kamilpinas12 姿态源码](https://github.com/kamilpinas12/Self_Balancing_Robot/blob/master/robot_stm/Core/Src/mpu6050.c)，重点函数 mpu_gyro_calibration、mpu_calc_x_angle；网页工具未取到正文，已通过公开codeload归档核验，保存原始文件和SHA256。
3. [lgitrt estimator.c](https://github.com/lgitrt/BalancingRobot/blob/main/STM32Code/BalancingRobot/Core/Src/estimator.c)，重点 estimate_pitch 的 rejected 分支、Joseph更新，以及 offset_kf_update；通过公开codeload取得，保存原始文件和SHA256。
4. [PX4 官方源码文档](https://px4.github.io/Firmware-Doxygen/d6/d52/attitude__estimator__q__main_8cpp_source.html)，代码行489～507；[ATT_BIAS_MAX 参数文档](https://docs.px4.io/v1.15/en/advanced_config/parameter_reference#ATT_BIAS_MAX)。
5. [Betaflight imu.c](https://github.com/betaflight/betaflight/blob/master/src/main/flight/imu.c)，重点 SPIN_RATE_LIMIT、imuIsAccelerometerHealthy、imuMahonyAHRSupdate。
6. [x-io 官方说明](https://github.com/xioTechnologies/Fusion/blob/main/README.md)、[FusionAhrs.c](https://github.com/xioTechnologies/Fusion/blob/main/Fusion/FusionAhrs.c)、[FusionBias.c](https://github.com/xioTechnologies/Fusion/blob/main/Fusion/FusionBias.c)。
7. [ArduPilot Measuring Vibration / The Leans](https://docs.ardupilot.org/copter/docs/common-measuring-vibration.html)。
8. [Bosch BMI270 数据手册](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bmi270-ds000.pdf)、[官方SensorAPI示例](https://github.com/boschsensortec/BMI270_SensorAPI/blob/master/bmi270_examples/accel_gyro/accel_gyro.c)。

## 与当前修复的关键差别

以下是对当前代码的审查判断，不是已经通过实物测试的结论。

1. **拒绝测量不等于冻结预测协方差。** 当前 attitude.cpp 在角度预测之后、P预测之前直接早退。角度继续随陀螺积分，不确定度却不随时间发展，与其状态模型不一致。lgitrt的拒绝分支明确保留 pp00/pp01/pp11。不能将两者称为语义等价。恢复大跳应通过正确门控、修正速率、重同步策略处理，不能只靠让P不增长来压住。
2. **必须有长期拒绝后的恢复/失效处理。** x-io明确实现拒绝和恢复；当前修复没有相同闭环。若实际残余陀螺零偏为0.8°/s，初始bias错误为0，连续拒绝加速度10s，单靠积分就可能多出约8°误差。把bias限制在±2°/s不会自动消除此误差。
3. **模长接近1g不保证测量可信。** 以直立传感器受到水平0.2g加速度为例：模长仅偏离1g约1.98%，加速度角却可偏约11.31°。这解释了为何lgitrt还检查创新及运动项，x-io使用方向残差，而不只检查模长。
4. **当前输出“防毛刺”也可能钉住角度。** 若Kalman内部状态和pitchPrev的差永久超过5°，每拍均输出旧pitchPrev，并不自动追上内部状态。必须纳入恢复测试，不能只验证理想陀螺下的慢倾。
5. **gyroIntegAngle不是独立真值。** 当前代码同样积分 gyroPitchRate-kalmanBias，因此不能用它独立证明Kalman bias是否正确；动态accPitch也不是真值。应使用独立实测倾角，以及仅扣固定启动零偏的原始陀螺积分作诊断对照。
6. **15/15只证明给定合成输入。** 当前TEST A将陀螺输入设为精确0.5°/s，真实零偏为0；全拒绝坏加速度后自然积分到15°。TEST C恢复前估计已经接近正确的5°，“恢复0秒”不证明能从错误角度恢复。应补残余偏置、已错误bias、可信模长下错误方向、长拒绝后失准恢复和毛刺钉住场景。
7. **不能先把结构定为唯一根因。** 当前混合方案确实改变了执行器控制律，但已知振动、采样混叠、姿态估计、方向/增益和机械松动都可能形成耦合。需要独立测量分离原因。

## 基于调研的建议顺序（尚未实施）

先用固定已知姿态、慢倾回正、振动保持已知角度三类工况验证估计器，保存原始三轴加速度/陀螺、采样时刻、量程/削顶、测量拒绝标志和bias。传感器偏置应在可靠静止窗口学习；将预测、测量拒绝、bias学习许可和失准恢复分开设计。若保留Kalman，采用一致的协方差预测/更新，不拿冻结P替代恢复机制。确认机械振动和采样问题后，再在低动态工况验证角度环，随后才闭合速度/位置环。

本报告不建议仅改两个常量就宣布修复；也不直接把别人的滤波阈值、D或P值移植到本车。

## 原始CSV审查补充

`ble_tune_log_20261126_192335_463_p26300.csv` 包含两段参数：D=5、K=0的12个D帧，以及D=20、K=0的22个D帧。按设备时间匹配fast数据：

| 段 | 设备时间（ms） | fast角度范围 | 对应时间跨度 |
| --- | --- | --- | --- |
| D=5 | 44084～55084 | -30.50～13.75° | 11s |
| D=20 | 56084～77084 | -11.95～6.03° | 21s |

因此不能将44.3°峰峰值、D=20、8.5秒和-20.9°/s bias合并成同一段工况。参数切换落在两次D采样之间，边界有约1s不确定性，但不能解释上述跨段混用。

前一份 `191356` fast数据为16.75s，净位移按既定 /1080 换算约-124.91mm，位置范围-104.31～23.75mm；后一份完整fast为33.75s，净位移约62.87mm，范围-35.88～110.88mm。它们不能直接写成1383mm/1239mm。这里只检查数据换算，不表示编码器实际机械尺度已完成独立标定。

## 复核资料

`imu-vibration-20261126-evidence/manifest.json` 保存公开源码归档来源、归档SHA256和已读源文件SHA256。只下载了研究需要的姿态文件；Wangshucai归档超过本轮20MB限制，未将未核实的DMP内部机制写成已证事实。网页分支会更新，复核时以本地文件校验值和本次取样内容为准。
