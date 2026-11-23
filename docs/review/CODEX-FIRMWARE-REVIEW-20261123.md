# STM32F407 两轮步进平衡车固件评审回执

评审日期：2026-11-23。仓库：D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase  
源码基线 HEAD：86cd07b4c0a8c74deae26f7776f51ad6eab0b43d。结论针对本地实际文件，包含工作区文件；不代表已烧录固件或 Flash 参数。

## 总体判断

低速禁止平移加速度积分、限制速度环追逐噪声的方向合理，但“100ms净位移速度就是瞬时速度真值”不成立，当前强制替换没有证明消除了故障根因。发现 P0：第二次 IMU 读取失败未进入保护、故障保留 SP、运行中 SAVE 缺少停机门禁；编译默认 I/N 还保留了已有失败实测的组合。建议先修保护与复位，再验证估计层，不应仅凭构建成功直接认定可上车。

## 问题清单

| 严重度 | 文件:行号 | 问题 | 为什么错 | 最小修改建议 |
|---|---|---|---|---|
| P0 | [main.cpp:325](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:325)、[main.cpp:358](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:358)；[control/speed_est.cpp:300](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:300) | 每拍读 IMU 两次，第二次失败被忽略 | 第一次成功会清 imuFailCount，tick400 内再次读取失败只返回 false，main 不检查，随后仍按旧姿态跑控制；若总是第一次成功、第二次失败，8拍保护永远不触发。正常情况也增加一倍读取事务 | 用一次 tick400() 的返回值作为唯一失败判断，移除后面的重复调用；不要只检查第一次 readBMI270 |
| P0 | [main.cpp:44](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:44)；[remote/remote_control.cpp:131](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/remote/remote_control.cpp:131)；[control/cascade.cpp:433](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:433) | 三条故障路径均保留 speedCmd | 统一复位未清 SP。倒地扶起或 IMU 恢复后，outerLoop 会重新使用旧 SP；MIN_HZ 门控也随之恢复。属于确定的恢复后意外运动入口 | 统一故障复位清 speedCmd、targetForwardSpeed、速度误差/微分/修正角；要求重新收到 SP 才恢复运动命令 |
| P0 | [panel/params.cpp:144](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/panel/params.cpp:144)、[panel/params.cpp:208](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/panel/params.cpp:208)；[panel/param_flash_f4.h:64](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/panel/param_flash_f4.h:64) | SAVE 的 idle 守卫不代表控制已停止 | 只判断手动/点动和 IMU 错误，不判断 SP、STEP 或控制停用。SP 巡航和 SP=0 自平衡均可通过；Flash 擦除还会关闭中断，直立环与软件 STEP ISR 无法正常运行。掉拍检测在操作返回后才执行 | SAVE 仅在明确停用控制且两路 STEP 已停止的维护态接受；执行前先停机，写后清状态与重建节拍，保持停用直到明确重新使能。只添加 SP==0 或车速小判据不足以允许直立运行中写盘 |
| P0（条件：无有效 Flash 或 DEF） | [control/cascade.cpp:21](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:21)、[control/cascade.cpp:27](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:27)、[control/cascade.cpp:39](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:39)；[panel/params.cpp:256](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/panel/params.cpp:256) | 编译默认仍为 K=-0.03、I=-0.30、N=2 | docs/refactor/FLASH-TEST-motion-v2.md 第1节已记录这个组合冲出并翻倒。误差8时P为0.24°，I每秒增2.4°；不考虑反馈变化，约0.73s就可推到2°限幅。不能将该默认当作安全回退；当前运行参数不确定 | 将编译默认与 DEF 回退改为已确认的保守基线，例如 K=-0.10、I=0、N=0.8；保持 O 的实车标定，检查已存 Flash 不会自动跟随源码改变 |
| P1 | [control/speed_est.cpp:88](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:88)；[control/balance.cpp:238](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/balance.cpp:238)；[main.cpp:414](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:414)；[remote/position_jog.h:34](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/remote/position_jog.h:34) | 新差分状态三条路径都未复位，倒地还只清位置外壳 | posDiffSpeed/ref/divider/mismatchCount 为文件内部 static，根本没有复位入口；150count跳变过滤不能识别小跳变，也不能清除旧窗口相位。倒地写 vehiclePosition=0 却未 reset positionOdom，下拍 update 又返回旧累计位置。IMU/掉拍也未对齐 encoderSpeed 和 lastEncoder 基准 | 增加 resetSpeedEstimator 快照接口，清差分历史/计数、速度滤波与 P；倒地先 positionOdom.reset(a,b)，再同步 vehiclePosition 和差分参考。普通掉拍保留位置坐标但重建测速时间基准 |
| P1 | [main.cpp:310](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:310) | 掉拍分支没有 return | 停机清零后继续处理此异常间隔，却仍用固定2.5ms做姿态预测。注意 clearOutputDiagnostics 已清 substep，默认直行输出通常不会同拍恢复；错误在于异常样本仍进入控制链 | 清状态、重基准后立即 return；长间隔恢复的姿态有效性另按下项处理 |
| P1 | [main.cpp:329](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:329)；[control/speed_est.cpp:212](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:212)、[control/speed_est.cpp:272](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:272)；[control/attitude.cpp:197](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/attitude.cpp:197) | IMU 失败跳过控制，但成功恢复后仍假定固定采样间隔 | 单次失败会跳过位置/外环/姿态更新，lastControlUs 却照常推进。编码器下次差分可能覆盖12.5ms以上仍乘5，差分窗口也按调用次数算100ms；姿态恢复仅积分2.5ms，漏掉实际运动时间 | 正常拍保持固定 dt；发生间断时记录实际成功时间间隔，测速按 elapsed 换算并丢弃不完整诊断窗口；姿态用实际可信 dt 或重获有效姿态后才恢复输出。imuFailCount 应饱和递增，避免 uint8_t 长故障回绕 |
| P1 | [control/speed_est.cpp:267](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:267)、[control/speed_est.cpp:279](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:279) | 比较不同时间特性的速度，随后硬替换并放大 P | posDiffSpeed 是100ms平均再经0.5低通；vehicleSpeed 是10ms编码器LPF再经KF。真实往返运动会出现净速度小、瞬时速度大的正常情况。强制替换后 P=1，使下次编码器权重约0.834（低速R=0.2），立刻重新跟随原测量，不能持续压制原测量异常，反而引入往返跳变 | 先将强制替换改为仅诊断；比较同一窗口累计的融合速度和位置差分，使用相同滤波，排除复位/源切换/间断窗口。确需纠正时明确可靠测量来源和对应方差，勿用固定 P=1 作为通用修复 |
| P1 | [control/speed_est.cpp:127](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:127)；[control/attitude.cpp:241](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/attitude.cpp:241) | 高速恢复1.0覆盖原振动降权 | attitude 刚算出的0.45/0.12被无条件改成1.0；低速禁用目标达到了，但原高速抗振门控被删除。3附近单阈值又可能切换。实际振幅影响不确定，当前预测量级较小 | 只在低速时把本拍 trust 置0，高速保留 attitude 给出的值；必要时实测后加小滞回，不盲调3这个阈值 |
| P1 | [control/cascade.cpp:313](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:313)、[control/cascade.cpp:322](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:322) | P死区不连续，且D仍追死区内噪声 | J=2、K=-0.10 时误差从1.99到2.00，P从0跳到-0.20°；目标角slew仅把它拆为两拍，并未消掉边界极限环。E非0时，死区内原始误差微分仍输出；当前E不确定 | 复用位置/直立环的连续死区：保留 rawError，effectiveError=sign(rawError)*max(abs(rawError)-J,0)，P与积分门控分别使用明确变量；若使用D，优先测量微分避免指令阶跃，至少不要误认为P死区会禁D |
| P1 | [control/motor.cpp:388](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/motor.cpp:388)；[control/balance.cpp:219](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/balance.cpp:219) | MIN_HZ在最终限幅之后逐轮抬升 | SP!=0门控可防停车持续抬速，但任意微小非零轮命令仍跳到60Hz，换号可从-60到+60，绕过S/H/软换向限制；L<60时还突破配置的最终限幅。两轮分别抬升也改变原共模/差模比例 | 评估本次估计修复时先禁用 MIN_HZ，避免混入第二个非线性；保留该功能则在抬升后遵守最终限幅，连续补偿并协调两轮及频率变化限制，不能按SP符号强制轮方向 |
| P1（验收） | [accept_speed_static.py:86](C:/Users/10905/.dsh-analysis/refactor-pinghengche/accept_speed_static.py:86)、[accept_speed_static.py:97](C:/Users/10905/.dsh-analysis/refactor-pinghengche/accept_speed_static.py:97) | 选择时间段后仍用整份日志时长算漂移 | pos来自sel，dur来自全部frames。100s日志中选10s、实际漂移3mm/s，会被算成0.3mm/s并误PASS。第34行还把speedError列设为34，实际 split索引35才是speedError，34是integratedMotorSpeedCommand | dur改为(sel[-1][0]-sel[0][0])/1000；F_SPEED_ERR=35。脚本本次未修改，不应沿用其裁剪窗口结果作验收证据 |
| P2 | [core/cfg.h:215](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/core/cfg.h:215)；[control/speed_est.cpp:87](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:87)、[control/speed_est.cpp:123](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:123) | 更新频率和根因说明误导 | 每100ms更新是10Hz，低通0.5不会变成5Hz；“IMU积出±20~29根因”也与该代码量级不符，规格§1b已撤回原判断 | 统一改为10Hz、低通时间常数约144ms；将IMU根因改为待验证假设，记录 rawVehicleSpeed、波动与窗口平均的差别 |

上述 P0 表示存在可导致失控的可达路径，不表示本次做过真车复现。源码默认危险组合与当前运行值分开处理；当前 K/I/N/O/E/MS 均未通过 BLE 查询。

## A 单位一致性

[control/speed_est.cpp:216](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:216) 的10ms编码器增量乘5正确；[control/speed_est.cpp:272](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:272) 的100ms位置差分乘0.05/0.1正确，后面的0.5低通是另一项运算。正常无丢拍时没有发现50ms/100ms单位错乘。

[control/cascade.cpp:255](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:255) 的 SP×0.2 为count/10ms；[control/cascade.cpp:273](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:273) 的X单位为(count/50ms)/count，trim与SP相加后量纲一致。Y仅限trim，MS限总速度，不应混淆。

[control/cascade.cpp:325](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:325)、[control/cascade.cpp:333](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:333)、[control/cascade.cpp:347](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:347) 的P/I/D分别以deg合成，再受N限幅。K=-0.10、N=0.8时纯P的原始误差阈值为8；当前硬死区在J外不扣J，仍为8。若改连续死区，相应原始误差阈值变成J+N/|K|。存在I/D时不可只按N/K判断饱和。

## B 符号一致性

[remote/position_jog.h:50](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/remote/position_jog.h:50) 和 [control/speed_est.cpp:249](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:249) 都对选路后的编码器增量取负，位置差分与速度同号。此前仅凭cfg提出的方向疑点已排除，不建议翻任一负号。

按用户给定SP正为后退，[control/cascade.cpp:255](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:255) 使位置斜坡正向增长，[control/cascade.cpp:267](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:267) 的target-actual使落后时trim与SP同向，代数一致。[control/cascade.cpp:347](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:347) P/I/D整体乘speedLoopDirection=-1；K与I同号正确，E若作为同一误差的D也须配合该反馈极性核验，不能仅看参数名。

[control/balance.cpp:159](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/balance.cpp:159) 的P为dir*Kp*(target-pitch)，D为dir*(-Kd*gyro)。若gyro是pitch的时间导数，这个相对负号正确，不能把balanceDirection=-1当bug。[control/balance.cpp:179](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/balance.cpp:179) 仅每4拍采样一次PD生成端点，400Hz执行持有的四分之一步；因此实际执行400Hz不意味着反馈带宽400Hz。其延迟可能影响快速恢复，但是否需要更改不确定，不在本次重写。

物理方向验证：固定姿态手推后退，要求位置差分和raw速度同为正；支撑防翻下分别SP +8/-8，净位移应正/负。若失败，先定位编码器与实车方向，再对照P/倾角/STEP路径，禁止一次翻多个方向常量。

## C 饱和与抗饱和

[control/cascade.cpp:333](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:333) 的候选积分先钳W，再比较候选与当前未限幅角；允许减小饱和幅值，典型的同向继续windup有防护。[control/cascade.cpp:351](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:351) 先夹N，再做slew，次序正常；但没有反映slew和下游实际执行能力的跟踪抗饱和，不能宣称完全无windup。SP!=0且误差进入J后保留积分是PI常见行为，不单凭这一点判bug。

[control/cascade.cpp:329](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:329) 在v2停车每拍清I；[control/cascade.cpp:408](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:408) 大角度每400Hz拍乘0.95。raw候选未加jogLeanOffset，但jogAngleControl路径主动清I（330行），因此未把正常jog叠加直接判成抗饱和缺陷。

运行时调小N后，[control/cascade.cpp:370](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:370) 只按slew逼近新N，旧speedAngleCorrection可能暂时超过新N。若N被定义为随时生效的硬安全上限，应在373行后再次夹当前correction；这是调参边界行为，当前没有其真车结果。

## D 更新时序与数据竞争

[main.cpp:442](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:442) 到 [main.cpp:490](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:490) 顺序为位置更新→100Hz速度修正→remote→outerLoop→权限→直立输出。400Hz/100Hz并不是两个并发任务，速度浮点状态都在主循环顺序更新；没有发现这里因普通float本身导致的ISR读写撕裂。

32位对齐float的单次32位SRAM读写在Cortex-M4上不会读到半个新值，但x+=y是读算写，不原子；多个字段更不是整体快照。依据：[Armv7-M Architecture Reference Manual A3.5.3](https://documentation-service.arm.com/static/5f8ff0a1f86e16515cdbf82c)。本结论限定对齐、单次字访问；不替代C++跨线程同步规则。

[control/speed_est.cpp:204](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:204) 与 [remote/position_jog.cpp:115](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/remote/position_jog.cpp:115) 各自保护两路编码器读，局部快照足够；两处快照间ISR仍可计数，这是时间差而非float错误。[panel/telemetry.cpp:278](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/panel/telemetry.cpp:278) 的两路计数直接打印不保证同一时刻，只影响诊断；需要对表时先短临界区读到局部变量。可将noInterrupts/interrupts改成保存并恢复PRIMASK，使函数可安全嵌套，不应扩大关中断范围包住滤波或格式化。

outerLoop使用上一拍outerLoopAuthority，然后本拍updateAuthority重新计算，最多滞后2.5ms；当前目标角仍立即受新权限约束。[main.cpp:371](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:371)、[main.cpp:377](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:377) 遥测在本拍位置/外环前，输出的是“新姿态+上一成功拍控制/位置”，不宜当全字段同拍快照。

## E 这次修复的数值核对

100ms窗口10Hz更新；低通alpha=0.5的时间常数为0.1/ln2≈144ms，窗口本身是区间平均，输出还有保持延迟。适合净漂移观察，不适合无条件代替快速速度反馈。位置差分与速度来自同一组编码器，并不是独立传感器真值。4Hz位置差分与瞬时速度的量级不一致，不能单独证明速度估计造假；积分和瞬时值必须用相同时间窗比较。

容差max(3,0.6|v|+2)量纲正确；v=0/3/10时容差3/3.8/8 count/50ms。它允许的低速误差已经足以产生0.3°以上P修正，且相对容差60%很宽。是否合适不确定，需要同窗噪声统计，先解决时间对齐再调容差。5次有效窗口代表约0.5s确认尺度，丢窗和失败会延长；并非故障出现后严格500ms内动作。

按 [control/attitude.cpp:230](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/attitude.cpp:230) 的±0.6g和 [control/speed_est.cpp:141](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/speed_est.cpp:141) 的GAIN=3、dt=0.0025，单拍IMU注入最大0.0045 count/50ms（每秒1.8），达不到0.02单拍限幅。在R=0.2、基础Q=0.2、P下限0.02、编码器测量恒0的数值代入中，100Hz纠正后稳态约0.164 count/50ms，K约0.099；不能由此得到±20~29。规格§1b虽然撤回根因正确，但其K≈0.33、最坏稳态1.8的数字也不是当前方程的结果。真实故障来自编码器抖动、真实往返运动还是别处，不确定。

关闭平移IMU预测不修改姿态Kalman，故没有直接“关闭后倾角估计滞后”的因果链；编码器仍100Hz更新。高速覆盖trust、慢窗口硬替换和保护后时间基准才是当前更具体的问题。数值代入仅验证方程量级，不等于真车闭环稳定性试验。

## F 三条保护路径清理核对

| 状态 | 掉拍 | IMU失败8拍 | 倒地75° |
|---|---|---|---|
| 直立频率积分/分频/换向状态 | 已清 | 已清 | 已清 |
| speedIntegral | 已清 | 已清 | 已清 |
| rampTargetCount | 锁到上次位置 | 锁到上次位置 | 置0，但里程内部未同步 |
| speedCmd | 未清 | 未清 | 未清 |
| speedAngleCorrection与D历史 | 统一入口未清 | 分支显式清 | 分支显式清 |
| posDiffSpeed/ref/divider/mismatch | 未清 | 未清 | 未清 |
| encoderSpeed1/2与测速基准 | 未重建 | 未重建 | 只重建lastCount，未清LPF |
| vehicleSpeed/P | 未清 | 未清 | 已清 |
| positionOdom内部坐标 | 保留坐标可接受 | 保留坐标可接受 | 未随vehiclePosition归零 |
| 异常分支return | 没有 | 有 | 有 |

依据：[control/balance.cpp:238](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/balance.cpp:238)、[control/cascade.cpp:433](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:433)、[main.cpp:310](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:310)、[main.cpp:335](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:335)、[main.cpp:398](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/main.cpp:398)。漏清差分会在恢复后计算跨故障速度或提前累计到第5次；漏清SP会重新启动旧运动；仅清vehiclePosition使遥测零点下拍反弹。75°单拍紧急与75°八拍确认相同，当前单拍先触发符合用户给定保护要求，不建议放宽到120°。

[control/attitude.cpp:204](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/attitude.cpp:204) 的毛刺门控只冻结pitch，不同步内部kalmanAngle；长故障后若内部新角离旧pitch超过5°，可能持续冻结并让倒地判断看旧值。这一触发是否在真车出现不确定；最小修法是拒绝姿态样本时向上报告无效，恢复时重建姿态一致状态，避免无限持有有效标志。

## 关键最小 patch

以下是评审建议，未应用源码。复位接口的实现和调用位置必须一起补，不能仅新增调用。

### 唯一IMU读取入口

main.cpp原325行改为：

```cpp
if (!control::tick400()) {  // 唯一一次：读取、成功后姿态和速度预测
    if (imuFailCount < IMU_FAIL_CONFIRM_COUNT) ++imuFailCount;
    // 保留原失败计数判据、停机清状态与return
    // ...
}
imuFailCount = 0;
// 删除原358行 control::tick400();
```

### 掉拍退出和运动命令清理

```cpp
// main.cpp 原310行分支，在清理与重基准后：
outerLoopDivider = 0;
return;

// 统一故障清理入口补充：
speedCmd = targetForwardSpeed = 0.0f;
control::clearSpeedLoopForMotionBypass();
// 调用新测速复位接口：用当前编码器快照、当前里程和时间重建。
```

倒地分支取resetCount1/2后，先 positionOdom.reset(resetCount1, resetCount2)，再把vehiclePosition/ramp/差分参考置0。测速reset需在speed_est.cpp内部清其static变量，通过speed_est.h声明；不应在main伪造extern访问static。

### 保留原IMU降权和连续P死区

```cpp
// speed_est.cpp 原127行，高速不覆盖updateAttitude本拍输出：
if (fabsf(posDiffSpeed) < IMU_TRUST_MIN_POS_SPEED)
    imuSpeedPredictionTrust = 0.0f;

// cascade.cpp 原322~325行：
const float rawError = speedError;
const float pError = copysignf(
    fmaxf(fabsf(rawError) - SPEED_ERROR_DEADBAND, 0.0f), rawError);
speedPContribution = speedKp * pError;
// 积分判据继续针对rawError；诊断明确区分原始误差与P有效误差。
// 这改变死区外P幅度，须重新检查破粘，不能宣称无损替换。
```

### 静态验收脚本

```python
F_SPEED_ERR = 35
dur = (sel[-1][0] - sel[0][0]) / 1000.0
```

## G 死区与静摩擦

[control/motor.cpp:388](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/motor.cpp:388) 的SP非0门控应保留其“明确运动请求”含义，不能删掉后让停车所有微修正都变成60Hz。60Hz=3.75mm/s≈2.03 count/50ms，与J=2接近。SP=1且I=0时，P很可能一直落在死区，MIN_HZ却仍对直立微修正生效，不能保证按命令方向连续爬行；扰动触发的正负输出可造成抖动。这个功能不能等同于给足0.5~0.7°破粘倾角。

[control/cascade.cpp:258](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/cascade.cpp:258) 在v2停车不断跟随当前位置，因此停车没有固定位置保持；再叠加清I和J，无法保证零漂移。这符合用户“不回位拉扯”的意图，属于行为边界，不判成与规格矛盾。[control/balance.cpp:192](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/control/balance.cpp:192) 的250ms换向软窗口也会削弱这一期间的制动/纠偏增量；是否救车变慢不确定，需依据频率/姿态轨迹判断，不能仅靠静摩擦常识改数值。

## 验证步骤

本次没有BLE连接、没有烧录。下列为用户在场执行的建议序列；SP 0是速度目标归零，不是断电急停。4Hz保护脚本也不是固件硬实时保护。先处理已列P0，再落地动态验证。

1. 支撑防翻条件下逐行发送（等各条回显，间隔约0.3s）：

```text
SP 0
^ 0,0
?
```

等待手动释放权限恢复到1，再设置已知保守试验配置：

```text
I 0
N 0.8
K -0.10
E 0
J 2
X 0.02
Y 2
M 2
MS 8
?
```

保留已标定O；不发送DEF、LOAD或SAVE。MS/SP是RAM运行参数，PAR不完整包含它们，分别检查“MS ok … SP=…”与“SP ok …”回显。更正前文初评：SP必须写“SP 0”，SP0会被两字母解析器拒绝，见 [panel/cmd.cpp:53](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/panel/cmd.cpp:53)。

2. 静置20s采集原始G帧，尽量同时保留D帧。G格式来自 [panel/telemetry.cpp:334](D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/panel/telemetry.cpp:334)：

```text
G,ms,pos100,speed1000,pitch100,target100,hz,req1000,rx
```

通过判据：median(abs(speed1000/1000))<2；abs(target/100-O)>=0.95*N的样本占比<5%；abs((末位置-初位置)/10.8/实际时长)<2mm/s。同时检查位置往返幅度和速度p95没有恶化。20s约80个G样本，该端点占比只是抽样指标，不能证明不存在两帧之间的bang-bang。

不要逐点比较瞬时速度与250ms净位移。用设备ms而非BLE到达时间，在至少1s共同窗口内比较：
v_pos = Δposition[count] * 0.05 / Δt[s]，
v_avg = 相同窗口速度按时间积分 / Δt。
4Hz仍可能混叠，明显不符只能判复核，不能据此直接认定IMU漂移。D帧split后索引17=融合速度、18=raw、23=位置、35=速度误差；源码注释序号不含时间戳，不能混用。

3. 静置通过后，短脉冲验证方向与停车：

```text
SP 8
```

最多约1s（约4个G样本）后：

```text
SP 0
```

待稳定约3s，再同样发SP -8，最多约1s后SP 0。建议监测阈值为距各自起点20mm或abs(pitch-O)>5°即终止测试并支撑；这些是主机测试边界，不是可靠硬急停。

通过判据：+8净位移为正、-8为负；持续稳定运动段量级接近8 count/50ms即14.8mm/s，最短脉冲不足以判稳态速度；停车后没有每约0.5s一次的目标角/速度重复跳变。若两方向都只有零净位移或抖动，判失败并记录，不能由MIN_HZ抬升推断已经破粘。命令后起步延迟超过0.5s记录为响应问题，0.5s为建议验收阈值而非已测系统上限。

4. SP=0、有人支撑时只改X 0，重复20s静置，对照X=0.02，随后恢复X 0.02。两条路径均应无持续假速度与饱和翻转。故障清理的内部状态、第二次读失败、掉拍和8拍保护无法通过正常BLE命令可靠注入验证；不能声称此序列已覆盖三条保护，应另做无动力故障注入和停机输出检查。posDiffSpeed及钳制次数目前未遥测，单凭G帧不能确认“确实发生第5次钳制”。

## 已执行验证与交付

已完整读取①六文件及state.h，并交叉检查imu/attitude、remote里程与调度、panel命令/参数/Flash/遥测、工程配置、两份规格与实测记录、BLE脚本及静态验收脚本。仅新增本评审回执，未修改固件、脚本或Flash。

构建命令：

```powershell
& 'C:\Users\10905\.platformio\penv\Scripts\pio.exe' run -d 'D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware'
```

结果：SUCCESS；RAM 8372/131072 B，Flash 90308/1048576 B。输出目录：C:/Users/10905/.platformio/build/pinghengche/black_f407zg。构建通过只证明当前源码可编译链接。

数值代入：以±0.6g上界、GAIN=3、400Hz预测与100Hz零编码器纠正，计算出稳态速度约0.164、K约0.099；用幅值20的1/1.5/2/2.5Hz连续编码器运动、基础Q进行20s数值代入，未触发5次钳制。因此没有把“常见1~2Hz必然每0.5s钳制”当作已证实结论；硬替换的时间特性与协方差回拉是代码上确定存在的问题，触发频度及真车是否震荡不确定。

