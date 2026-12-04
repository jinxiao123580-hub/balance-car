# Fusion 姿态融合接入（2026-11-30）

状态：代码已接入，三个固件环境编译通过，主机数值回归通过。**尚未烧录、未连接车辆、未做实车验证。** 用户要求“改好后我说烧录就只烧录”，本轮在构建归档后停止。

## 接入范围

- 官方来源：[x-io Fusion](https://github.com/xioTechnologies/Fusion/tree/e660a6fdbc1663a99855c680be6683fbfc95e840)，固定提交 `e660a6fdbc1663a99855c680be6683fbfc95e840`。AHRS C 源码及依赖头文件保存在 `software/firmware/lib/Fusion`，保留 MIT 许可证；`upstream.json` 记录原文件 SHA256。上游算法未作修改。
- `control/attitude.cpp` 使用完整六轴 AHRS，调用 `FusionAhrsUpdateNoMagnetometer`；替换旧二状态 Kalman、动态 R、创新门控、加速度冻结、判据低通和在线 bias 学习，没有在库外另叠加恢复计时器。
- 保留 BMI270 读取时已有的安装符号翻转。在此基础上，用同一个正交旋转把加速度和陀螺都映射为 Fusion 坐标：`(X,Y,Z)Fusion=(Z,Y,-X)legacy`。单位保持 g / deg/s，采样率 400Hz。
- 开机静态采样条件、样本数量和超时保持现有值；新增第三轴 gyro 零偏均值，并用平均三轴重力初始化完整四元数。开机倾斜不会被当作零角度，固定安装角 `pitchZero` 仍然生效。
- 输出使用 Fusion 重力向量投影 `atan2(-gravity.x,gravity.z)-pitchZero`，保持历史俯仰角符号及超过 90° 的表示范围，避免直接用 Euler pitch 折回影响倒地判断。
- 位置、速度、平衡控制、O 参数、前后移动和电机启动逻辑未作本轮修改；无新增启动锁定。原前向线加速度/速度预测接口保留。

## 本次试用设置

| 设置 | 当前值 | 说明 |
| --- | --- | --- |
| sampleRate | 400Hz | 与现有 CONTROL_DT 一致 |
| gain | 0.5 | 上游示例起点，尚未实车调参 |
| accelerationRejection | 10° | 显式开启方向异常拒绝 |
| rejectionTimeout | 5s | 显式开启上游持续拒绝恢复；不是车辆启动等待或电机锁定 |
| 启动收敛 | 上游原有 3s 增益渐变 | 初始四元数已用实测重力种入，不从 0° 慢慢追开机姿态 |
| 在线零偏学习 | 关闭 | 不包含 FusionBias；仅使用开机三轴静态校准，避免两套 bias 算法同时补偿 |
| gyro overrange recovery | 关闭 | 未读取实际陀螺量程，不把示例的 2000°/s 当成本车事实 |

D/G 帧字段数量与尺度保留。旧 CSV 名称 `kalmanBias1000`、`dynamicRx1000` 以及 bias 窗口 min/max 继续占原列位，但本版均为 0，不能把这些列再解释成正在学习零偏或 Kalman 测量权重。Fusion 内部状态暂未增加到遥测协议。

## 验证结果

主机测试直接编译未修改的 Fusion C 源码和实际 `attitude.cpp`，不是 Python 重写算法。入口：`software/firmware/test/run_attitude_guard_regressions.py`，转至新的 `run_fusion_attitude_regressions.py`。旧 Kalman 专用夹具保留作历史参考；改前源码已归档在构建目录的 `before/`。

17 个数值行为场景全部通过，覆盖初始倾角/安装角、正反慢倾、动态跟踪、超过 90°、复合横倾与绕重力转动、三轴开机零偏扣除、单点及短时方向异常、持续误差恢复、加速度缺失、非有限数据、幅值振动以及前向加速度接口。

- 收敛后突然持续输入 30° 重力方向而 gyro 为 0：前 4s 保持拒绝，20s 时输出 29.983°，不再无限保持旧角度。
- 收敛后方向从 25° 以 0.7°/s 增至约 46°，gyro 为 0：30s 时输出 44.600°，持续误差后恢复有效校正。
- 静止重力、残余 gyro 偏差 0.8°/s、15Hz 幅值振动：输出约 1.599°、在线 bias 仍为 0。这体现本次 AHRS 的有限稳态误差，**不代表温漂被学习消除**。

这些是人工传感器序列，用于验证算法行为，不是车辆动力学仿真，不足以证明实际振动、线性加速度或温漂问题已经解决。

原有停车保持 17 项、方向/总目标角 10 项以及混合模式定距解析/规划/控制回归均通过。`git diff --check` 通过。

| 构建环境 | 结果 | RAM（PIO口径） | Flash（PIO口径） |
| --- | --- | --- | --- |
| wsc | 成功 | 8552 B | 96248 B |
| wsc_uart | 成功 | 8904 B | 96832 B |
| black_f407zg | 成功 | 8492 B | 95844 B |

## 后续烧录约定

产物及完整源码哈希清单：[firmware/20261130-fusion/manifest.json](firmware/20261130-fusion/manifest.json)。主机姿态验证日志：[attitude-results.log](firmware/20261130-fusion/attitude-results.log)。

默认待烧录使用此前的 `wsc` 混合控制环境；另两个环境只完成构建核对并归档，没有主动切换控制方案。`wsc` ELF SHA256：

```text
74877f50b324f6d0240369cffbb824c75c3a7de34ba5b6f03bddf672001cfb35
```

用户明确说“烧录”后，只上传此已验证映像并做写入校验/复位，不改源码、不重新调参、不连接蓝牙、不发送运动指令、不追加实车测试。可使用已安装 PlatformIO 支持的 `run -d software/firmware -e wsc -t nobuild -t upload` 避免重新编译；执行前核对缓存 ELF/BIN 与归档哈希，如缓存被其他构建覆盖则使用已归档的同一映像。

本轮未执行上述上传命令。
