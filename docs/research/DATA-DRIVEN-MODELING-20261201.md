# 平衡车数据建模：研究依据与实验边界

本轮始于2026-12-01，截止目标为北京时间2026-12-02 08:00。目的：研究怎样从当前采集的数据逐步建立贴近实车的模型，并量化目前缺口。当前没有连接、烧录或驱动车辆。

## 文献调研

### 直接相关：双轮车灰箱辨识

Hassan, M., Moustafa, A., Moness, M. (2024). **Modeling and Parameters Estimation of a Self-Balancing Two-Wheeled Vehicle**, Journal of Advanced Engineering Trends 43(1), 373–381. DOI: [10.21608/jaet.2022.144785.1197](https://doi.org/10.21608/jaet.2022.144785.1197)。[期刊原始页面](https://jaet.journals.ekb.eg/article_340487.html)。

已核实期刊元数据与摘要；PDF首次获取超时，尚未逐式复现全文。论文采用拉格朗日非线性结构、闭环采集、离线优化及分块参数估计。这支持采用“先建立物理结构，再辨识有效参数”的路线；不构成其方法或精度已经在本车复现的证据。

### 步进驱动的建模

Kung, F. (2019). **A Tutorial on Modelling and Control of Two-Wheeled Self-Balancing Robot with Stepper Motor**, Applications of Modelling and Simulation 3(2), 64–73。[出版方全文](https://arqiipubl.com/ojs/index.php/AMS_Journal/article/download/71/57)。

已读取出版方全文中的建模部分。它针对脉冲驱动步进电机，适合讨论速度/加速度指令与直流电机电压输入之间的区别。不能将其他车辆的参数或控制增益直接移植到本车。

### 不稳定系统的闭环辨识与独立验证

Fischer, T., Karachalios, D. S., Zhavzharov, I., Abbas, H. S. (2024). **Closed-Loop Identification and Tracking Control of a Ballbot**。[作者预印本](https://arxiv.org/html/2404.14845v1)。

已读取方法和验证章节。这是球平衡车，不能照搬几何或输入映射；但它也使用步进速度输入，在稳定闭环内施加外部多正弦激励，辨识具有指定结构的闭环模型，再利用已知控制器关系分离被控对象，并使用另一组数据验证。关键启发是记录独立外部激励，处理反馈噪声相关性；直接回归闭环中的电机指令与带噪状态，并不自动得到无偏的物理参数。

### 执行器不能省略

Framing et al. (2020). **EduBal: An open balancing robot platform for teaching control and system theory**, IFAC PapersOnLine 53-2, 17168–17173. DOI: [10.1016/j.ifacol.2020.12.1722](https://doi.org/10.1016/j.ifacol.2020.12.1722)。[RWTH机构仓储全文](https://publications.rwth-aachen.de/record/817517/files/817517.pdf)。

已读取执行器和组合模型章节。其直流电机齿隙与本车不同；可借鉴的思路是先辨识执行器的较慢动态，再将其纳入整车模型。它还明确区分相对车身的轮角与地面位移，提醒本车核对坐标定义。

### 一个容易误用的“神经网络辨识”例子

Khan et al. (2022). **Efficient System Identification of a Two-Wheeled Robot (TWR) Using Feed-Forward Neural Networks**, Electronics 11(21), 3584. DOI: [10.3390/electronics11213584](https://doi.org/10.3390/electronics11213584)。[出版方全文](https://www.mdpi.com/2079-9292/11/21/3584)。

原文训练数据来自Simulink运动学仿真，输出主要为平面位置与航向。它不能作为“实车低频日志足以恢复直立动力学”的实验证据。本项目不以仿真训练集上的高拟合度代替实车泛化验证。

## 已有开源代码与参数的使用方式

- [lgitrt/BalancingRobot](https://github.com/lgitrt/BalancingRobot)：模型、仿真与真实硬件资料均存在。本地已有2026-12-01取证，commit `dfa31fb4a9c52059f02f9de77e2aeed7dfff9e0e`，见 `direct-step-20261201-evidence/sources.json`。在线核对其[机械配置](https://github.com/lgitrt/BalancingRobot/blob/main/simulation/config/mechanical.json)时为浮动main，不假称与本地固定commit完全一致。其轮质量66g、执行器35ms只作为其他车辆的参考锚点，不能标作本车实测。
- [kamilpinas12/Self_Balancing_Robot](https://github.com/kamilpinas12/Self_Balancing_Robot)：STM32、NEMA17、TMC2209，与本车驱动类型接近。本地取证commit `df098b1af9ceecce6faafd70f22eabe93a4600c3`。用于核对驱动接口和单位，不作为本车质量、重心或模型精度的证据。
- [PLEXIGLAS厂家技术表](https://www.plexiglas.de/files/plexiglas-content/pdf/technische-informationen/222-7-PLEXIGLAS-Resist-EN.pdf)：PMMA典型密度1.19g/cm³。用于亚克力CAD体积的质量估计，材料牌号与加工尺寸的不确定性另行保留。

## 指定几何版本及本地证据

用户指定DSH对话“查询平衡车模型文件”。已通过dsh-bridge读取该精确会话 `session-6a6f6dd0-d53a-46ed-9204-a89614e594ba` 的近期内容，再核对本地模型文件。

采用：`D:/AI项目总库/02_机器人与机械工程/平衡车/模型/实物近似模型/步进电机版/实物近似模型_步进电机版.glb`，13个具名组件，无Jetson、相机、雷达及传感器塔。GLB保留毫米，导出后Y为竖直，X为轮轴。轮直径约65mm、轮距159mm、轮轴高度99.5mm。电机和部分零件是复杂/非封闭网格，不能把视觉包围盒或均匀材质直接当成准确质量属性。PCB模型README还标注了可能拼板的尺寸疑点。

来源与SHA256见 `../validation/analysis/data-identification-20261201/geometry-audit.json`。电机商品原图已人工查看：MS42C 283g，带编码器MS42CG 294g，额定1.68A、1.65Ω、3.2mH，转子惯量55g·cm²。原图为 `../references/vendor/WHEELTEC-MS42DC/MS42C_产品信息_20261103.png`。55g·cm²是转子量，不是整车俯仰惯量。

## 可辨识量与不可辨识量

1. 现有数据可先研究局部低频遥测预测与慢速运动趋势，所有长度按固件名义尺度标注。
2. 质量、重心和惯量不能因优化器给出唯一数字就视为分别辨识成功；本轮先使用动力学组合系数。
3. 原始快帧4Hz、慢帧1Hz，而控制400Hz。按250ms零阶保持重放STEP，丢失了期间的100次控制更新；即使真实模型已知，也可能重放失败。
4. 快帧缺少同步角速度、完整IMU、每轮实际STEP累计数、来源切换与完整参数。慢帧能够辅助排除试验条件变化，但不能插值补出真实高频输入。
5. 参数快照、源码和正在运行的固件版本需建立对应关系；本轮不假定本机当前源码等于全部历史录制版本。
6. 当前倾角与速度是车端估计量，不是外部真值；模型拟合这些量只能先称为遥测预测。

## 验证约定

首轮 `baseline-v1` 在拟合前按整份录制固定3/1/1训练、验证、测试，不随机打散时间行。仅验证集选择正则化与数据模型，随后报告一次测试集结果。每个预测窗口只初始化历史状态，后续不注入真实未来输出；使用未来实测电机命令属于条件输入重放，不能宣传为可独立运行的闭环数字孪生。

首轮测试集已经查看；后续基于结果调整的CAD先验与数据清洗实验必须标为探索性分析。最终确认需要新的、固定配置且未参与模型开发的整次实车试验。

保留失败模型、负拟合分数、碰边界的参数和发散窗口。不为让图好看而删去大误差，不把工程假设区间称为后验可信区间。

## 扩展方法：弱形式动力学检验

Bortz, D. M., Messenger, D. A., Dukic, V. (2023). **Direct Estimation of Parameters in ODE Models Using WENDy: Weak-Form Estimation of Nonlinear Dynamics**, Bulletin of Mathematical Biology 85, 110. DOI: [10.1007/s11538-023-01208-6](https://doi.org/10.1007/s11538-023-01208-6)。[作者开放全文](https://pmc.ncbi.nlm.nih.gov/articles/PMC10556152/)，[原始代码](https://github.com/MathBioCU/WENDy)。

弱形式通过分部积分把导数转移到已知光滑测试函数上，减少直接对带噪实测量求导的问题。完整WENDy还处理自变量误差及协方差加权；本项目的 `weak_form.py` 只实现了这一数学思路下的简化线性约束回归，**不声称完整复现WENDy**，也不声称它解决闭环偏差或采样混叠。

本车局部方程写成 `theta'' = a*theta - b*theta' - c*q'' + d`，q是编码器相对位移。用端点函数值及一阶导数均为零的sin⁴测试函数积分，可用theta与q直接构造残差，不必依赖4Hz快帧中缺失的角速度，也不必对它们数值求二阶导。

这是一种**方程一致性诊断**，不是从电机输入独立预测车辆的验证。脚本先在已知解析多正弦动力学上恢复系数，再在原始数据和固定配置cohort上比较无约束、宽物理约束与几何先验约束。固定配置cohort中扣除的O仍然只是控制器平衡基准，不是外部测量的真实竖直角。

## 观测模型：Fusion输出也需要建模

已核对本机`attitude.cpp`及[x-io Fusion原始说明](https://github.com/xioTechnologies/Fusion)。AHRS将陀螺积分与其他传感器反馈结合，并用加速度方向异常拒绝与恢复机制处理动态误差。估计姿态并不是独立的机械真值；增益、安装旋转、IMU杆臂加速度、传感器带宽和启动过程都属于观测链。

若地面轮轴位移为x、传感器位于轮轴上方h_s，小角度下传感器水平加速度还包含`h_s*theta_ddot`；直接用加速度计算倾角时，平移与旋转加速度都可能被解释为重力方向变化。这是需要辨识/核验的观测模型，不应通过任意可变偏置把所有物理拟合失败吸收掉。

本项目`observation_audit.py`进一步比较了**固件400Hz积分后再记录的陀螺角增量**与融合角增量。该信号和1Hz瞬时角速度是不同的观测：不能对后者简单梯形积分去冒充前者。两者共享陀螺，相关性不能作为独立真值验证。
