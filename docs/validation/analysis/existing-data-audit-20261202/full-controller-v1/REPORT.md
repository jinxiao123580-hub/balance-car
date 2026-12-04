# 完整运动闭环与仿真可信度证据

本阶段完成现有数据审计之后的位置、定距、转向、限幅及默认板故障闭环补齐。slave已部署独立运行接口；实时只读残差通路保留。所有结果来自既有资料、冻结固件或软件模拟，没有实车操作、原始数据新增上传、固件刷写或实车参数下发。

## 控制逻辑是否复现正确

参考版本为controller-source-v1/snapshot-1，81个冻结文件逐一哈希仍一致。主机oracle直接提取原始loop()、balance/cascade/position/manual/turn及SP/ST处理函数，GPIO输出替换为内存，通信无操作，tick400/tick100的真实姿态/速度估计器替换为给定观测；BATCH3_BOARD=0。不是整套Arduino或硬件运行验证。

19组、37200拍逐拍核对全部通过。active、reason、序号、闩锁、分频器、失败/倒地/掉拍/命令超时/停车计数、到达窗口计数的差异均为0。浮点数值采用评分前明确的绝对容差：电机0.1Hz、位置参考0.02count等，详见parity-results.json。实际最大电机误差0.06285229Hz（名义STEP换算3.9282679e-06m/s），参考位置最大误差0.00462200count。这些是数值移植误差，不能解释为实车物理精度。

覆盖正负运动、驻车、定距到达双窗口、持续超时、断心跳、来源改变、X/K门控、SP续发及500ms超时、手动释放、转向斜率与共模余量、10°闩锁与回零解锁、ST、7/9拍IMU失败、单拍75°倒地、掉拍后重算、时钟/序号回绕及随机扰动限幅。原生参考另有关键分支的行为断言，避免只有两份实现互相一致。

## 固件中需要保留的真实行为

- 定距超过timeout后reason=TIMEOUT，仍active，目标保留；不能把超时当成已到达或自动撤销。
- ST清速度指令、积分/参考与电机输出，但不锁存，当前实现也没有主动取消活跃定距；随后直立环与定距仍可能重新输出。
- IMU连续失败少于8拍保持上次输出，第8拍及以后清状态并停输出；恢复后重新控制。
- 调度掉拍分支清输出和状态后没有return，同一次loop仍可继续读取观测并重新计算输出。
- 倒地确认阈值与紧急阈值目前同为75°，因此单拍紧急判据即可成立。
- captureCurrentPositionTarget只清speedIntegral诊断字段，不直接清StepPid内部积分或外环slew状态；移植保留这一点。

这些是冻结版本的行为记录，不是在本次任务中修改固件策略。命令适配器从组件边界进入jog/manual命令，不声称覆盖完整串口分发器；batch3的电源/EN/显式ER锁存路径没有纳入本模型。

## 闭环物理假设与失败

保留19组请求、76个执行器/阻尼假设情景：54个达到设定计算时长，22个越过12°物理模型区域后停止。达到时长只代表计算完成；任务是否ARRIVED单独记录。电机共模/差模限幅在所有情景均满足：True。

固定P80/D5仅为软件测试夹具，不是实车推荐值；没有搜索最有利增益或按结果修改质量/COM/惯量。原默认P50/D1在名义35ms执行器、初始2°下约0.748s越过12°区域，失败保留。P80/D5、初始0.5°、50mm定距在名义假设下20s仍TIMEOUT，端点误差约25.65名义mm；这不能证明实车会发生相同误差。

以下仅列35ms、阻尼3的名义假设，其余三种和完整轨迹均在physical-scenarios/。传感器80°注入只改变观测，真实车体仍在小角度模型内，用于测试软件故障，不是在模拟80°车体动力学。

| 请求 | 计算结果 | 仿真秒 | 峰值真实模拟倾角° | 定距状态 | 定距端点误差/名义mm |
|---|---|---:|---:|---|---:|
| original_default_failure | outside_12deg_model_region | 0.748 | 12.133 | NONE / inactive | — |
| hold | completed | 20.000 | 0.500 | NONE / inactive | — |
| jog | completed | 20.000 | 0.504 | TIMEOUT / active | 25.65 |
| speed | completed | 20.000 | 0.500 | NONE / inactive | — |
| turn | completed | 20.000 | 0.500 | NONE / inactive | — |
| sp_loss | completed | 10.000 | 0.500 | NONE / inactive | — |
| heartbeat_loss | completed | 10.000 | 0.500 | LINK_LOST / inactive | 68.89 |
| imu_short | completed | 10.000 | 0.500 | NONE / inactive | — |
| imu_long | completed | 10.000 | 0.500 | FAULT / inactive | — |
| overrun | completed | 10.000 | 0.500 | FAULT / inactive | — |
| fall_sensor | completed | 10.000 | 0.500 | FAULT / inactive | — |
| st | completed | 10.000 | 0.500 | RUNNING / active | 20.56 |
| quantized_jog | completed | 20.000 | 0.529 | TIMEOUT / active | 26.39 |
| positive_zero_bias | completed | 20.000 | 0.501 | NONE / inactive | — |
| negative_zero_bias | completed | 20.000 | 0.500 | NONE / inactive | — |
| white_observation_noise | completed | 20.000 | 0.500 | NONE / inactive | — |
| linear_sensor_bias_drift | completed | 20.000 | 0.500 | NONE / inactive | — |
| zero_k | completed | 20.000 | 1.236 | NONE / inactive | — |
| acceleration_and_motor_saturation | outside_12deg_model_region | 7.480 | 12.044 | NONE / inactive | — |

![闭环证据](closed-loop-evidence.png)

## 噪声、漂移及真实性限制

姿态可叠加固定种子的独立高斯白噪声，陀螺同理；可加正负常量零偏或线性漂移。种子在各执行器假设间相同，可复现配对扰动。0.1°姿态噪声、0.2°/s陀螺噪声、0.01°/s偏置漂移是敏感性输入，未从4/10Hz日志辨识成真实400Hz噪声谱。真实融合器噪声通常有时序相关，不能用这些人工白噪声实验宣称已经还原无噪声真值。

速度可选编码器1理想反馈或100Hz量化差分，后者也不是固件Kalman估计器。位置固定采用编码器1，没有假装双轮平均；转向会改变编码器1相对共模位置，因此同时显示两条位置曲线。偏航仅按159mm轮距作差分轮速运动学，未包含偏航惯量、轮胎接触、打滑/失步、扭矩/电池电压限制。质量、COM、惯量、35/15/80ms延迟和阻尼仍为资料或工程先验，四种情景不是可信区间。

当前工作区与冻结快照相比有0份文件变化、0份缺失，逐项记录于source-integrity.json；其他工作可以继续修改固件。本模型只能声明与所列冻结版本一致，不能不经重验就声明与后续固件始终一致。构建器检查已核对Python控制器及其依赖哈希，防止悄悄更换实现后继续使用旧通过标记。

## 与现有日志审计结合的使用结论

跨文件审计见../credibility-audit-v1/REPORT.md：181个合格文件不等于181次独立试验；4Hz一秒终点仅27/170文件优于目标角延迟基线，中位RMSE约0.481°对0.333°。不能因近期两段长时误差较小就宣布全工况准确。10Hz最终模型见过部分训练数据，诊断分数不作独立泛化证据。

现在可以在不接实车时运行完整运动控制情景，也可在用户手动连接蓝牙后继续只读观察250ms条件模型与实测残差。实时条件模型、400Hz物理先验仿真、真实硬件三者没有混为一种验证。进一步提高真实性应优先复现实际估计器、依据允许辨识的组合参数进行跨工况留出验证；现有日志无法单独确定的质量/重心/惯量保留区间或先验，不能靠优化器得到一个数就称为测量结果。

## 复现与验收

在项目根目录依次执行：

```powershell
python software/live-simulation/validate_motion.py
python software/live-simulation/test_full_simulation.py
python software/live-simulation/build.py
python software/live-simulation/check_api.py
node --check docs/validation/analysis/existing-data-audit-20261202/live-twin-v1/ui.js
python software/live-simulation/report_motion.py
```

已运行9项完整物理场景检查、6项原实时模型检查、12项隔离API检查、JS语法检查及上述19组主机核对。隔离API使用20条offline_test合成遥测，监督训练可用条数为0；生产服务没有注入假遥测。部署回执保留先前软件备份、文件哈希和进程号，随机路径与Tailscale绑定不变，没有开机自启。
