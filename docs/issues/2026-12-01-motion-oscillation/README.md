# 未解决：步进平衡车能站立，但定距前后运动几乎没有净位移并伴随往复

**状态：OPEN，2026-12-01。** 当前希望先获得平顺、明显的前后净移动和足够量程，不以精确毫米定位为前置条件。

## English summary

A STEP/DIR balancing robot can remain upright, but approximately 50 mm position-reference moves produce almost no net encoder displacement. Oscillation is present both while holding position and during commanded motion. Increasing velocity gain often accompanies larger oscillation. The latest tested firmware uses encoder 1 only and one velocity low-pass filter; removing the previous velocity Kalman/IMU prediction path did not resolve motion tracking.

This directory contains selected telemetry, a comparison plot, diagnostic controller excerpts and first-hand reports of similar symptoms. It does **not** establish a unique root cause or provide a known-good firmware release. Root-level software on this documentation branch is the previous repository baseline; use `control-snapshot/` to inspect the experimental controller discussed here.

## 硬件与当前控制

- STM32F407ZG、BMI270、双步进电机、TMC2209独立STEP/DIR。
- 编码器1为电机尾部AB磁编；当前ISR只数A相双边沿。编码器2仍记录，不参与控制。
- 控制400Hz，位置/编码器速度更新100Hz，完整遥测约1Hz、快速遥测4Hz。
- 距离参考 → 位置P及轨迹速度 → 速度PI → 动态目标倾角 → 直立PD轮加速度 → 积分为STEP频率。
- 编码器1速度保留alpha=0.4单层低通；PID路径不再进行IMU速度积分或速度Kalman二次修正。
- 已烧录测试版本20261201V，PROFILE=9。ELF哈希见[manifest.json](manifest.json)。没有在本次文档上传中烧录或修改参数。
- 仍使用历史换算10.8count/mm、0.0625mm/STEP。所有下文mm都是**显示尺度**，不是已标定物理距离。用户报告显示100mm可能仅对应实际几mm，但当前优先解决有效运动，不强求精密标定。

## 实测证据

原CSV追加了多次上电数据。本目录只抽取最后一次上电：完整帧458行，设备时间11.084–468.084s；快速帧1835行。避免把前次上电的同名时间段混在一起。

| 本次设备时间/s | 状态 | K/I/X | 显示位置峰峰值/mm | 显示反馈速度范围/mm/s |
| --- | --- | --- | --- | --- |
| 70–86 | 定距执行 | 10/1/1 | 2.870 | -29.21～+34.40 |
| 87–101 | 超时后的停车 | 10/1/1 | 3.241 | -24.94～+25.36 |
| 146–156 | 停车 | 5/1/1 | 0.926 | -8.22～+8.39 |
| 157–172 | 定距执行 | 5/1/1 | 0.833 | -8.65～+7.48 |

上表是完整帧采样统计，不是400Hz历史的绝对峰值。P/D/O参数记录为50/1/1。157–172秒参考位置推进49.62显示mm，编码器位置首末变化约-0.278显示mm。K较小时往复较小，但没有实现目标距离，因此不能宣告通过。

![停车与定距对照](parking-vs-motion.png)

图中157秒开始运动，红色位置参考平滑推进，蓝色位置仍主要往复。起步需要姿态变化，但不意味着持续来回振动是正常或必要的行走策略。

数据来源：[完整帧](data/run4-full.csv)、[快速帧](data/run4-fast.csv)。运行 `python reproduce.py` 可用Python标准库核对行数、哈希、来源、速度链和表格数据。

## 已尝试与当前边界

| 改动/试验 | 结果 |
| --- | --- |
| 行走速度直接叠加STEP输出 | 曾出现平衡修正抵消行走分量；没有解决持续净运动 |
| 改为速度PI连续生成目标倾角 | 能保持站立，但定距跟踪仍弱、存在往复 |
| 编码器1独立反馈 | 已确认来源固定1，避免两路平均/自动切换这一变量 |
| 停用旧速度Kalman与IMU速度积分 | 最新数据speed1000逐行等于raw1000；震荡和跟踪问题仍存在 |
| 面板绘制车端缓变参考 | 消除了最终目的地阶跃造成的显示误导，不是物理减振修复 |
| 调低K至5、I至1 | 部分段落往复减小，但仍几乎没有净移动 |
| 增大直立D | 用户反馈会自激；本份CSV参数栏缺少D变化对照，不能定因 |

K在记录中多次变化，341.084秒后X从1增至10；有手推鲁棒性测试，大突变不能全部解释为自发失稳。4Hz遥测会混叠，不能将采样谱峰直接当成真实震荡频率。参考机械模型在D=5下通过不等于本车D=1实测通过。

## 别人是否遇到过

详见[相似案例与证据级别](SIMILAR-CASES.md)。已找到同类第一手记录，包括速度目标突变后摇摆、D噪声/采样延迟、TMC2209对STEP时序敏感、零速附近倾角修正过强等。它们是排查方向，不是本车已确诊的问题。

## 当前最值得核对的两个移植细节

### 1. 更正：IMU已写入并回读400Hz，仍需观测运行中就绪状态

**2026-12-01复核更正：**此前报告漏看了main.cpp的setup调用链。实际流程是initBMI270 → configureBMI270_400Hz → calibrateIMU；configure函数写入并回读ACC_CONF/GYR_CONF=0xAA。不能再用SparkFun库的默认100/200Hz推断本车实际运行数据率。此前“代码没有显式配置/回读ODR”的表述已撤回。

仍未验证的是运行中每拍数据就绪情况、读取耗时和真实测量到输出延迟。读到I2C数据不等于该拍两种传感器都有新数据；反过来，某拍DRDY缺失也不自动证明故障。后续准备仅观测计数的诊断版本，不改变400Hz配置、增益或电机使能。该诊断版本尚未烧录，不能把它的代码或检查结果当成实车结果。

### 2. B-ROBOT的速度估计含车身俯仰角速度修正

[B-ROBOT主循环](https://github.com/jjrobots/B-ROBOT_EVO2/blob/master/Arduino/BROBOT_EVO2/BROBOT_EVO2.ino) 用轮速和角度差分构造速度，再进入PI。本车当前直接用电机编码器相对转速。若编码器参考系是转子相对车身，需核对平移速度与车身角速度的机械关系和符号；不能直接复制它的经验系数25。当前速度与角速度相关，不足以单独证明应补偿多少。

## 希望讨论的问题 / Questions for reviewers

1. The setup already writes and verifies 400 Hz registers. How should runtime data-ready ratios and acquisition latency be measured before altering gains?
2. For a motor-mounted relative encoder, what pitch-rate correction and sign follow from this robot's wheel geometry and coordinate convention?
3. Are the velocity-to-tilt gains and the acceleration-integrating STEP actuator dynamically compatible? How can we distinguish sensor delay from mechanical/driver effects without interpreting low-rate aliases as actual vibration frequency?
4. Which minimal, single-variable test would demonstrate useful net motion while preserving the existing upright response?

下一步优先观测运行中IMU就绪比例和耗时，再核对速度定义。保持编码器1及已有控制结构，避免同时改D、K、I、X；不继续用增益增大强迫移动。用户未要求在此次上传中修改固件或烧录。
