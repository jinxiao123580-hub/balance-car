# 相似公开案例：症状相近不代表根因相同

检索核对日期：2026-12-01。以下优先采用作者自身实物经验、原始代码和论文，不把论坛建议当作已验证修复。只保留短摘要和源链接，不转载全文。

## A. 同为步进平衡车：速度命令变化后震荡，以及D/传感器时序问题

来源：[Krystian，Mistakes I made while making a self-balancing robot](https://krystianch.com/sbr/)，2025-09-06。

作者报告速度目标突变会使车震荡甚至倒下，通过平滑目标改善；另记录过IMU数据率低于控制频率造成延迟、陀螺噪声影响D，以及更换TMC2209后因STEP/DIR时序出现抽动。文中给出各自修复和演示，属于作者第一手经验。

与本车相关：D增大自激、行走往复、相同驱动系列。局限：他的车无轮编码器，本车已有缓变目标且STEP实现不同，不能照抄其最低频率或参数。优先借鉴检查方法：传感器更新与控制时序、角速度信号、目标连续性、脉冲波形。

## B. 站立较好，前后运动更容易震荡

来源：[RobotShop，demej00 的实物讨论](https://community.robotshop.com/forum/t/self-balancing-robot-with-yellow-motors-on-smooth-surface/106683)，2024-06-16/17回复。

作者直接报告改变控制周期后站立与运动表现不同，某些较长周期下前后运动更容易摇摆，电池位置也改变运动与驻车表现。**此帖没有给出一个已经确认解决全部运动问题的最终方案。**

与本车相关：站稳不等于运动稳定。差异：直流减速电机、无编码器，不能把其周期或大I建议复制到本车。

## C. 步进平衡车论文：小速度导致过强倾角修正

来源：[Fredrik Ihrfelt、William Marin，Self-balancing robot，KTH 2020](https://www.diva-portal.org/smash/get/diva2:1462103/FULLTEXT01.pdf)，正文第27–28页（PDF第41–42页），§5.1–5.2。

试验中更强的平衡角修正伴随更大超调与震荡；作者将零速附近小运动引起过大目标角变化列为可能解释。还报告微步更细后运动更平滑。未来工作提出速度PID，**提出不等于已验证实现**。

与本车相关：增强回位或速度反馈不一定减少摆动。差异：控制律、结构与参数不同，论文不能证明本车问题就是某个增益过大，更不能推出应直接改硬件细分。

## D. 已有串级速度/角度PID，仍前后来回

来源：[Arduino Forum，Self-Balancing Robot keeps moving forward and backward](https://forum.arduino.cc/t/self-balancing-robot-keeps-moving-forward-and-backward/926814)，2021-11。

原作者使用编码器速度外环和倾角内环，仍无法驻车。讨论涉及加速度对重力角估计的影响，以及更新时序。**未找到足以证明某条回复最终解决问题的对照验收。**只用于说明同类症状确有公开记录。

## E. 可核对的参考实现，不是同症状修复案例

[JJRobots B-ROBOT EVO2](https://github.com/jjrobots/B-ROBOT_EVO2/tree/master/Arduino/BROBOT_EVO2) 的源码包含位置PD、速度PI、目标倾角、直立PD及积分成步进速度；速度估计考虑车身角速度，D含目标变化项。它没有“前进就必须持续摆动”的策略。当前工程只采用主关系，不能宣称是该项目完整复刻。

## 对本车的结论

有人遇到过非常相近的症状，但公开案例涉及多种不同原因。最有价值的是拿可观测检查项逐个验证：先核对IMU数据新鲜度与时序，再看速度参考系和闭环增益，最后核对驱动波形。此处未建议恢复固定倾角开环、直接强推STEP、继续加位置D或随机增大D/K。
