# 可运行的4Hz平衡车经验模型

生成日期：2026-12-02。来源为slave完成的`delay-position-slave-v1`实验。**模型可运行，真实性尚未通过实车确认。**

## 文件

- `selected-model.json`：按验证组选择的12帧延迟ARX模型，正则化alpha=1.0。远端与本机文件SHA256均为`ffec38a009683f52e5b89c2ef832b600bfca57318167b87a825302a0c1b83bc6`。
- `sampled_model.py`：只依赖Python和NumPy的离线、逐步模型接口；无串口、蓝牙、网络或真实车辆控制。
- `demo-inputs.json`：固定测试cohort中的12个历史状态、11个历史命令和后续实测命令；没有真实未来输出反馈。
- `demo-output.csv`：120步、30秒的自由递推输出。
- `export-parity.json`：便携接口与原实验批量预测核对，最大状态差约3.47e-18；JSON跨Windows/Linux换行规范化后与slave逐字节一致。
- `slave-selected-model.json`：从slave单独取回的模型副本，保留作传输验证证据。

## 使用

在本目录执行：

```powershell
python sampled_model.py --model selected-model.json --inputs demo-inputs.json --output replay.csv
```

Python调用：

```python
import json
from sampled_model import SampledVehicle
artifact = json.load(open('selected-model.json', encoding='utf-8'))
inputs = json.load(open('demo-inputs.json', encoding='utf-8'))
car = SampledVehicle(artifact, inputs['state_history'], inputs['command_history'])
prediction = car.step(inputs['future_commands'][0])
```

每次step推进0.25秒，输入为名义STEP轮速m/s。输出为相对记录O的估计倾角（度）、编码器相对区间速度和累计相对位移。首次调用需要12个历史状态对（角度rad、区间速度m/s）和前11个命令。后续状态由模型自身递推；实际控制器产生什么命令需由调用方提供。

名义换算：10800count/m、0.0625mm/STEP。它们尚未通过滚动距离标定，输出不能当作外部测得的地面真值。

## 已有证据

源文件为2026-12-01 20:17的录制。按完整上电周期epoch0/1训练、epoch2验证、epoch3测试，并在固定配置cohort边界截断。验证组约67帧、测试组1557帧；选择参数时未使用本次epoch3误差，但整份原文件在更早研究中已查看，因此只称探索性结果，不称新的独立确认。

| 1秒预测方法 | 倾角RMSE | 区间速度RMSE | 相对位移RMSE |
|---|---:|---:|---:|
| 延迟ARX | 1.644° | 9.131mm/s | 6.230mm |
| 保持当前状态 | 3.163° | 14.183mm/s | 10.132mm |
| 训练均值 | 1.930° | 8.954mm/s | 6.710mm |

3秒相对位移RMSE约11.225mm，均值基线约11.317mm；改善很小。30秒自由递推图中振荡幅度逐渐衰减、位置存在偏移，不能只展示短窗口数字来声称精准复现车辆。

## 适用范围与后续

用于离线重放、辨识流程验证和低频观测方法比较。它没有分别辨识出可靠的质量、重心、惯量和驱动动态，也没有验证换控制器后是否仍成立；模型不确定性尚未标定。

当前物理模型和质量工程先验另见`../geometry-slave-v1/physical-priors.json`与主项目`software/system-identification/vehicle_model.py`。物理先验模型尚未拟合通过，不与本经验模型混称为已完成的数字孪生。下一步见`../NEXT-CAPTURE.md`。
