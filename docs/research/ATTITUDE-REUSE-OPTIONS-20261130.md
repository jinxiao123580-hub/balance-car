# 姿态估计直接复用候选（2026-11-30）

用户希望复用已有完整逻辑，避免继续自行叠加Kalman修补。本轮仅查阅官方源码和文档、对照本机接口；未修改生产代码、未连接车辆、未烧录。以下是候选判断，不是本车性能验收。

## 首选候选：x-io Fusion

- 作者仓库：[xioTechnologies/Fusion](https://github.com/xioTechnologies/Fusion)，嵌入式C库，MIT许可。
- 官方简例直接调用 `FusionAhrsUpdateNoMagnetometer`，不需要磁力计；输入gyro为度/秒、acc为g，与当前SparkFun BMI270读数单位匹配。仍须适配本车轴向、符号和安装角，并以400Hz显式配置sampleRate。
- 完整AHRS已有启动收敛、角速度量程恢复、加速度方向残差拒绝、长期拒绝后的恢复及可读状态，不需要本项目再自行拼接同类恢复计时器。
- **默认不等于已启用所有保护**：本次查到的main源码默认 accelerationRejection=0、rejectionTimeout=0，拒绝关闭；官方Advanced示例显式设置拒绝10°和超时5s。示例值不能当作本车已验证值。
- 独立 FusionBias 使用角速度幅值阈值及持续时长判断静止；默认3°/s、3s。它不读取编码器或加速度方向，不能宣称能可靠区分本车的所有慢转动。接入AHRS时可先保留开机静态校准，避免同时运行旧Kalman bias与FusionBias两套补偿；在线bias是否启用另行验证。
- 当前main API使用 `sampleRate` 和 `rejectionTimeout`。旧资料中的 `recoveryTriggerPeriod` 等字段与新版本不同，接入时必须固定上游版本，不能混用示例。

判断：**对于本次“长期拒绝重力后失锁”的问题，优先验证完整Fusion AHRS，比继续在现有Kalman上追加恢复逻辑更合适。** 这是按所需功能和本机接口作出的工程判断，尚未完成本机编译和实车验证。

## 对照方案

| 实现 | 官方已有内容 | 本车适配判断 |
|---|---|---|
| [JJRobots B-ROBOT EVO2](https://github.com/jjrobots/B-ROBOT_EVO2/blob/master/Arduino/BROBOT_EVO2/MPU6050.ino) | 步进平衡车；100Hz下0.99/0.01互补滤波，启动gyro校准检查样本标准差，在线offset带限幅慢修正 | 最简单的同类整车参考。MPU6050寄存器驱动不适用于BMI270；可复用融合/校准思路，但要按400Hz重算时常和验证在线零偏假设。没有Fusion同等的显式长期拒绝恢复状态。 |
| [VQF 官方文档](https://vqf.readthedocs.io/en/latest/) | 完整C++实现、六轴/九轴融合、在线陀螺偏置估计；另有BasicVQF简版 | 若更重视完整静止/运动偏置估计，可作为另一个完整候选。BasicVQF没有完整版本的在线bias功能，不能混称；资源开销与STM32接入尚未实测。 |

## 建议复用边界

保留BMI270驱动与开机校准、O设定及位置/速度/直立环接口。将 `attitude.cpp` 的核心角度融合切换到上游完整实现，只写轴向/单位/频率/初始姿态及现有pitch/gyro输出的适配层；不将两套姿态算法的门控与bias同时叠加。先以旁路或离线夹具核对静止、慢倾斜、动态加速度、失锁恢复和启动阶段，确认坐标与动态响应后再申请实车烧录。

任何六轴融合仍依赖正确校准与重力可观测条件，持续线加速度、轴向错误或振动混叠不会因换库自动消失。不能把今天CSV中1Hz的角度/gyro快照当成400Hz原始IMU数据完整回放。

## 查阅的一手资料

- [Fusion README](https://github.com/xioTechnologies/Fusion/blob/main/README.md)
- [FusionAhrs.c](https://github.com/xioTechnologies/Fusion/blob/main/Fusion/FusionAhrs.c)
- [FusionBias.c](https://github.com/xioTechnologies/Fusion/blob/main/Fusion/FusionBias.c)
- [官方Simple C示例](https://github.com/xioTechnologies/Fusion/blob/main/Examples/C/Simple/main.c)
- [官方Advanced C示例](https://github.com/xioTechnologies/Fusion/blob/main/Examples/C/Advanced/main.c)
- [B-ROBOT MPU6050融合与校准源码](https://github.com/jjrobots/B-ROBOT_EVO2/blob/master/Arduino/BROBOT_EVO2/MPU6050.ino)
- [VQF 文档与算法论文入口](https://vqf.readthedocs.io/en/latest/)

以上查的是2026-11-30可访问的main/文档内容，尚未下载固定提交的依赖或修改PlatformIO lib_deps。后续实际接入必须固定版本并保存来源/许可。
