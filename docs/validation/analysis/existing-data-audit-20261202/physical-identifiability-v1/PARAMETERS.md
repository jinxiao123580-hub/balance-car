# 平衡车物理参数与证据表

2026-12-02；无Jetson、无相机的步进电机版。所有数据均来自现有资料；本轮无网络访问、无补采、无硬件操作。

本表区分厂家规格、CAD尺寸、工程情景和数据辨识。空值表示未确定；数值存在不代表已经由实车日志确认。

| 参数 | 数值或情景 | 单位 | 证据 | 辨识结论及限制 |
|---|---|---|---|---|
| 重力加速度 (g) | 9.807 | m/s² | 模型约定 | 模型常数；标准重力取值，不是本车日志估计的当地重力 |
| 轮半径 (r) | 0.0325 | m | geometry, model_readme | CAD名义尺寸可读；有效滚动半径未标定；此前工程范围31.5–33.5mm；轮胎变形、滑移与实际轮径未确定 |
| 轮距 (track) | 0.159 | m | model_readme, geometry | CAD装配尺寸可读；本次平面俯仰模型不靠该量辨识；未独立测量实车 |
| 单电机质量 (m_motor) | {"MS42C": 0.283, "MS42CG": 0.294} | kg | motor_product | 厂家规格锚点；不是本车称重或数据辨识；此前283–309g范围的上限是工程余量，非厂家公差；实际型号/附件质量仍有条件 |
| 整车物理总质量 (m_total) | 未确定 | kg | previous_prior, geometry | 当前速度输入模型不能从运动单独确定绝对质量尺度；不得把有效质量或车体质量写作整车总重；部件资料只能提供条件约束 |
| 车体固定部分质量 (body_mass_kg) | {"p05": 0.9614, "median": 1.049, "p95": 1.138} | kg | previous_prior, geometry | 工程先验情景；遥测未独立确认；p05/median/p95是2000组假设情景分位数，不是置信区间；惯量使用包围盒近似，混合材料质量中心未验证 |
| 车体质心高于轮轴 (com_above_axle_m) | {"p05": 0.01391, "median": 0.01631, "p95": 0.01874} | m | previous_prior, geometry | 工程先验情景；遥测未独立确认；p05/median/p95是2000组假设情景分位数，不是置信区间；惯量使用包围盒近似，混合材料质量中心未验证 |
| 质量一阶矩H=m*h (first_moment_kg_m) | {"p05": 0.01381, "median": 0.01713, "p95": 0.02079} | kg·m | previous_prior, geometry | 工程先验情景；遥测未独立确认；p05/median/p95是2000组假设情景分位数，不是置信区间；惯量使用包围盒近似，混合材料质量中心未验证 |
| 车体绕轮轴俯仰惯量 (body_axle_inertia_kg_m2) | {"p05": 0.001001, "median": 0.001203, "p95": 0.001431} | kg·m² | previous_prior, geometry | 工程先验情景；遥测未独立确认；p05/median/p95是2000组假设情景分位数，不是置信区间；惯量使用包围盒近似，混合材料质量中心未验证 |
| 含轮转动折算的有效质量 (total_effective_mass_kg) | {"p05": 1.15, "median": 1.278, "p95": 1.415} | kg | previous_prior, geometry | 工程先验情景；遥测未独立确认；p05/median/p95是2000组假设情景分位数，不是置信区间；惯量使用包围盒近似，混合材料质量中心未验证 |
| 单轮质量 (m_wheel) | [0.035, 0.095] | kg | previous_prior, research_notes | 假设范围；不能与轮惯量/其他质量独立分离；其他GitHub车66g仅为参考，不能充当本车参数 |
| 电机转子惯量 (J_rotor) | 5.5e-06 | kg·m² | motor_product | 厂家标称55g·cm²；不是整车俯仰惯量；传动比与转子/耦合器动静分配属于模型假设 |
| 单轮含转子等效旋转惯量 (J_wheel) | k*m_wheel*r² + J_rotor, k=0.35..1 | kg·m² | previous_prior | 工程形状假设；与轮质量存在补偿关系；轮子为非封闭混合材料网格，不由视觉体积直接计算真实惯量 |
| 亚克力密度情景 (rho_PMMA) | [1160, 1220] | kg/m³ | research_notes, previous_prior | 材料参考；未确认具体牌号；质量由封闭CAD体积乘密度估计；非称重 |
| 支架材料情景 (rho_bracket) | [2700, 7850] | kg/m³ | previous_prior, geometry | 铝/钢材料尚未确认；两种材料离散情景；±5%仍为工程假设，非材料公差证明 |
| 电池质量 (m_battery) | [0.11, 0.23] | kg | previous_prior | 假设范围；12V 2200mAh口述不等于明确型号；电芯不在当前GLB具名部件中 |
| PCB及元件质量 (m_PCB) | [0.04, 0.115] | kg | previous_prior, model_readme | 假设范围；装配版本有疑点；当前STEP疑似拼板，CAD元件体积不是实际装配重量 |
| 可能缺失电池仓盖 (m_lid) | 0.0078 | kg | battery_spec, geometry | PLA体积推算；是否安装未知；GLB只有battery_bay_black；不可自动认定缺失或自动加到最终总重 |
| 编码器距离尺度 (counts_per_m) | 10800 | count/m | current_nominal_config, encoder_implementation | 固件名义值；未获得独立长度标定；厂家1024脉冲、当前A相CHANGE若按2048count/rev且轮径65mm，理论约10029count/m；条件不等于历史实车配置 |
| STEP距离尺度 (metres_per_STEP) | 6.25e-05 | m/STEP | current_nominal_config | 固件名义值；未获得独立长度标定；若1.8°、16细分、65mm轮径成立，理论约0.000063814m/STEP；实际细分由硬件决定且历史设置未确认 |
| 电机额定电流 (I_rated) | 1.68 | A | motor_product | 厂家规格；不是实测运行电流或TMC2209当前设定 |
| 电机标称内阻 (R_phase) | 1.65 | Ω | motor_product | 厂家规格；现有日志不能辨识；缺少相电压/相电流同步观测 |
| 电机标称电感 (L_phase) | 0.0032 | H | motor_product | 厂家规格；现有日志不能辨识；位置和STEP遥测不足以单独确定电气参数 |
| 电机静力矩 (T_holding) | 0.353 | N·m | motor_product | 厂家规格3.6kgf·cm；不是转速下输出力矩、扭矩曲线或实车摩擦测量 |
| 重力组合系数 (a) | -14.54 | s⁻² | telemetry_0, telemetry_1, telemetry_2, telemetry_3, telemetry_4, telemetry_5, telemetry_6, telemetry_7, telemetry_8, telemetry_9, previous_prior | 仅当前方程的条件回归结果；物理辨识未通过；a、b拟合为负；施加正物理约束触边；全秩和剖面最小值不能证明物理真实性 |
| 有效俯仰阻尼系数 (b) | -0.9792 | s⁻¹ | telemetry_0, telemetry_1, telemetry_2, telemetry_3, telemetry_4, telemetry_5, telemetry_6, telemetry_7, telemetry_8, telemetry_9, previous_prior | 仅当前方程的条件回归结果；物理辨识未通过；a、b拟合为负；施加正物理约束触边；全秩和剖面最小值不能证明物理真实性 |
| 编码器加速度耦合系数 (c) | 1.277 | m⁻¹ | telemetry_0, telemetry_1, telemetry_2, telemetry_3, telemetry_4, telemetry_5, telemetry_6, telemetry_7, telemetry_8, telemetry_9, previous_prior | 仅当前方程的条件回归结果；物理辨识未通过；a、b拟合为负；施加正物理约束触边；全秩和剖面最小值不能证明物理真实性 |
| 执行器时间常数 (tau) | {"previous_reference_s": 0.035, "conditional_boundary_fit_s": 0.001} | s | research_notes, telemetry_0, telemetry_1, telemetry_2, telemetry_3, telemetry_4, telemetry_5, telemetry_6, telemetry_7, telemetry_8, telemetry_9, telemetry_10 | 没有可靠辨识；35ms是其他车参考；正确区间平均观测模型的1–1600ms搜索仍贴1ms下界，不可解释为电机1ms |
| 名义输入输出增益 (k_nominal) | {"Nov12": 0.9126, "Nov10_refit": 0.8775} | dimensionless | telemetry_0, telemetry_1, telemetry_2, telemetry_3, telemetry_4, telemetry_5, telemetry_6, telemetry_7, telemetry_8, telemetry_9, telemetry_10 | 指定输入保持/观测假设下的条件增益；与编码器距离尺度、STEP尺度和跟踪/滑移因素混合，不是已标定的电机物理增益 |
| 融合角固定偏差/物理竖直/配平基准 (beta_pitch) | 未确定 | rad | research_notes | 不能由当前常值项唯一分离；d_observed=d_external-a*beta；O是控制器参数，历史中值也不是物理竖直 |

## 逐部件质量账本

以下范围沿用此前明确的工程假设，端点不是实测公差；CAD闭合性不等于材质或质量中心已知。

| 部件 | 质量情景g | 依据 |
|---|---|---|
| battery_bay_black | 12.00–24.00 | 电池仓PLA体积估算14.5g；包含仓盖时另增约7.8g，是否安装未确认 |
| bracket_left | 23.85–76.66 | CAD体积×铝/钢两种材料情景；±5%为假设 |
| bracket_right | 23.85–76.66 | CAD体积×铝/钢两种材料情景；±5%为假设 |
| coupler_left | 3.00–12.00 | 此前工程假设；动静归属尚未细分 |
| coupler_right | 3.00–12.00 | 此前工程假设；动静归属尚未细分 |
| pcb_board | 20.00–45.00 | 此前工程假设；STEP可能是拼板，体积不作为真实装配质量 |
| pcb_components | 20.00–70.00 | PCB元件此前工程假设；混合材料与拼板疑点 |
| plate_carry_platform | 20.79–21.86 | 封闭CAD体积×此前PMMA密度情景1160–1220kg/m³ |
| plate_motor_connector | 32.35–34.02 | 封闭CAD体积×此前PMMA密度情景1160–1220kg/m³ |
| stepper_left | 283.00–309.00 | 厂家MS42C 283g / MS42CG 294g；上限309g为此前工程余量，非厂家公差 |
| stepper_right | 283.00–309.00 | 厂家MS42C 283g / MS42CG 294g；上限309g为此前工程余量，非厂家公差 |
| wheel_left | 35.00–95.00 | 未知轮质量；此前35–95g假设，其他车66g只作参考 |
| wheel_right | 35.00–95.00 | 未知轮质量；此前35–95g假设，其他车66g只作参考 |
| battery_cells_missing_from_glb | 110.00–230.00 | 此前口述12V 2200mAh及工程假设；无型号/称重证据 |
| wires_fasteners_missing_from_glb | 10.00–40.00 | 此前工程假设；不是已盘点的实物重量 |

## 来源清单

JSON内同时保留完整SHA256。当前固件仅证明现用名义单位与实现，不自动代表所有历史录制版本。

- `geometry`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/data-identification-20261201/geometry-audit.json>)；SHA256 `65e9e67313ccf6275bdff7c5f5e9c5a3c2edbc6617c24954155f86ed402dd73c`。
- `previous_prior`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/data-identification-20261201/geometry-study-v1/physical-priors.json>)；SHA256 `da25b7ee8ad56a3ff8324e9c353cc1685b1337648ef1cedce642a721f4258fc2`。
- `motor_product`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/references/vendor/WHEELTEC-MS42DC/MS42C_产品信息_20261103.png>)；SHA256 `fb4d4591865015e4eaeebc499c975df118178b696131e43613e86d7f6b8b2b30`。
- `model_readme`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/平衡车/模型/实物近似模型/步进电机版/README.md>)；SHA256 `f7fdd2b5160eed1687110e267bfe4797e99817a185dcca587fa65cfa545cad7f`。
- `battery_spec`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/平衡车/模型/电池仓/battery_spec.json>)；SHA256 `8df77047f709ba297baf64cf000d4fb7a0af23e3512e18c0dd9eab9e07e0fac5`。
- `research_notes`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/research/DATA-DRIVEN-MODELING-20261201.md>)；SHA256 `f09ce4f9c31dad42c168a80f436bf46a7a6d7b74829dfedd14c1fd68c5082633`。
- `cached_repositories`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/research/direct-step-20261201-evidence/sources.json>)；SHA256 `38ace1c46e292ff3a0a10b31452851e1a5d97d96a5c78786adc014299b74ffe6`。
- `current_nominal_config`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/firmware/src/core/cfg.h>)；SHA256 `124afb9d1b6524957bb2320d697a60f88066adb0ba5b81e1af2610eedfc3f297`。
- encoder_implementation：[分析时归档](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/existing-data-audit-20261202/physical-identifiability-v1/evidence-at-fit/motor.cpp>)；SHA256 8cd37ed69cbcf1a99db4571f4244370f5ee61dc17a68d5ac58d0aba688cd4aab；原工作区文件之后出现并行修改，详见报告。
- `model_equations`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/software/system-identification/vehicle_model.py>)；SHA256 `ef56824ee27c6a5fd939843682c254be36655174593b62284ab9e7c2b9abf300`。
- `telemetry_0`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-kick/amp_0.30.g.csv>)；SHA256 `394c86e31caaec4a39f74df2ac18a57a067dfc58a9beee75e2b48047c0f518a9`。
- `telemetry_1`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-kick/amp_0.45.g.csv>)；SHA256 `2ba946cea1755a352af9c8e52aca57e15d9d0378a94e6b3c7fee387e1c9ab4d0`。
- `telemetry_2`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-kick/amp_0.60.g.csv>)；SHA256 `c2724d1cf38592f18216b0db1a59ed4754ead60814ec6ced8bfa00075763dc6d`。
- `telemetry_3`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-kick/k01.g.csv>)；SHA256 `5fcd2f9c71eb43308da77d6662ea60d50d0300e635ab9eac2b25849bedcbdd77`。
- `telemetry_4`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-kick/k02.g.csv>)；SHA256 `42bc6b7f2e331aa0c4cbede759ac8f997fedcfb460e7aac6fd354f4a8676dd84`。
- `telemetry_5`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-kick/k03.g.csv>)；SHA256 `8c72b95b20642815f1011bc1df84dd8c6aa540670d8d961934cd20c8afa55096`。
- `telemetry_6`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-kick/pair01.g.csv>)；SHA256 `00de5cfb81df2364fe302e8ec59fc5829b804cc722aa0b2d60451876fcbb17a7`。
- `telemetry_7`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-kick/pair02.g.csv>)；SHA256 `ba7584a67fa51f39ed2412966d71a3519ff55a8eb86567efd66dd8e6bbdfbfac`。
- `telemetry_8`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-kick/pair03.g.csv>)；SHA256 `94f208a93c1ebc34947e290a054c5a72105067b4650ada96f6403139050ab9b1`。
- `telemetry_9`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/analysis/20261112-pulse/p03.g.csv>)；SHA256 `36839d30f1be4b0499ffdd37b607bc45e911280693f543c34865c6736c6ef74d`。
- `telemetry_10`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/PlatformIO项目/pinghengche/balance-car-showcase/docs/validation/recordings/ble_tune_log_20261110_093305_006_p11152.fast.csv>)；SHA256 `63e2daac04c79eb51100b0347a1f0e9d384dec09a3ce2dbfd5aafc60ab4a5fd1`。
- `glb_original`：[本地文件](<D:/AI项目总库/02_机器人与机械工程/平衡车/模型/实物近似模型/步进电机版/实物近似模型_步进电机版.glb>)；SHA256 `d952a9509f301e9fa4308f3771e377c0ddfca24d9761d07e201de8c93482cb5c`。
