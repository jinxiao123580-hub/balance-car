# 直接合成 STEP 控制的源码对照（2026-12-01）

结论：有开源实现将平衡、速度和位置反馈合成到电机控制量，而不采用“速度环输出目标倾角”。现有串级是可选实现之一，不是唯一必要结构。两个核对的项目仍持续闭环平衡，没有采用行走期间关闭平衡、到指定步数再恢复直立的分段方式。

只读取公开源码和本地控制调用，本次没有改固件、重新编译、烧录或发送车辆命令。

## 1. kamilpinas12 / Self_Balancing_Robot

- [固定版本robot.c](https://github.com/kamilpinas12/Self_Balancing_Robot/blob/df098b1af9ceecce6faafd70f22eabe93a4600c3/robot_stm/Core/Src/robot.c)
- [固定版本stepper_lib.c](https://github.com/kamilpinas12/Self_Balancing_Robot/blob/df098b1af9ceecce6faafd70f22eabe93a4600c3/robot_stm/Core/Src/stepper_lib.c)
- 硬件：STM32、NEMA17、TMC2209，README标记Under development。

`control_step()`每拍将角度、角速度、位置误差、速度和位置积分加权合成`speed_delta`；限幅后累加到轮角速度，再调用`stepper_set_speed()`更新STEP定时器。位置来自一侧已发步数，速度反馈由速度命令估算。控制器在线时以当前位置加速度前瞻生成位置参考。

这证明可以不显式生成目标倾角。它不是单纯在STEP频率上加一个行走常量，也没有独立的“到点后才直立”状态。其步数里程不能检测失步和轮胎滑动；本车有编码器，适配时应保留实测位置。参考控制增量没有显式dt，调用周期是增益的一部分，不能原样改成400Hz。

## 2. lgitrt / BalancingRobot

- [固定版本controller.c](https://github.com/lgitrt/BalancingRobot/blob/dfa31fb4a9c52059f02f9de77e2aeed7dfff9e0e/STM32Code/BalancingRobot/Core/Src/controller.c)
- [固定版本stepper.c](https://github.com/lgitrt/BalancingRobot/blob/dfa31fb4a9c52059f02f9de77e2aeed7dfff9e0e/STM32Code/BalancingRobot/Core/Src/stepper.c)
- 硬件：STM32G474、A4988、AS5600编码器。

`controller.c`提供PID与LQR。PID中，位置误差只修正目标速度；角度误差、角速度和速度误差直接合成轮加速度。`controller_update()`将加速度按dt积分为轮速，限制加速度及总轮速；驱动按轮速生成STEP。

位置参考由请求速度积分。速度请求归零后，参考位置保持，平衡、速度制动和位置反馈继续共同工作，没有到点时切换平衡环。其LQR则把位置、速度、角度、角速度合成加速度，并有位置积分。

作者公布的实车估计器比较主要使用LQR；PID/LQR比较属于仿真研究。不能把PID源码及仿真当成本车硬件验证，也不能声称PID已具有相同实车定位精度。

## 与当前车的关系

当前烧录的是wsc混合版：位置→目标速度→倾角修正→WSC角度PD→STEP频率。

工程中已有`scheme_lqr.cpp/.h`参考模块，但在现有main/balance调用及PlatformIO环境中没有接入，不能把“文件已存在”说成“目前正在运行该算法”。

更符合用户简化意图的候选是参考lgitrt的PID控制骨架，保留现有传感器、编码器、STEP定时器，只考虑更换控制合成方式：

```text
目标速度 = 行走请求 + 位置误差纠偏
轮加速度 = 角度反馈 + 角速度反馈 + 速度误差反馈
轮速命令 += 轮加速度 * dt
STEP频率 = 轮速命令 / 每STEP行程
```

其中系数包含适配本车坐标的符号；此处不是可直接下发的控制参数。移动时推进目标位置；定距时目标位置固定；到位后保持同一控制律，位置误差及速度误差逐渐收敛。

复用的重点是控制流程，不是沿用别人的数值，也不是在现有WSC最终频率上再叠加第二套控制。输出从频率变为加速度后，P/D/K单位及时间尺度改变，需要重新推导方向与整定，不能继续把当前P=600、D=2、K=0.1当作同义系数。

## 证据保存

原始公开代码保存在`docs/research/direct-step-20261201-evidence/`，`sources.json`记录固定commit、原始URL、Git blob SHA1和本地SHA256。下载内容未执行。此前研究笔记中的概括以本次固定版本源码为准。

