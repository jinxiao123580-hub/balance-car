# 新工况候选：短时ARX与轮积分组件

本轮不是一个已经验证的完整车辆数字孪生。两个组件分别保存，不把轮位移拟合成功当成俯仰动力学已恢复。

## 轮运动组件

wheel-motion-model.json的gain为0.9295467894，1000Hz STEP换算输入名义速度0.0625m/s，每250ms按下式更新：

```python
q_nominal_m += 0.9295467894 * step_hz * 0.0000625 * 0.25
```

q是编码器相对车身轮角换算的名义长度，不是外部测得的地面位移。输入为4Hz记录点值零阶保持近似，未保存的400Hz脉冲变化和外力仍可能造成误差。gain是条件输入输出比值，不等于真实轮径、m/STEP、失步率或整车质量的独立标定。

gain只用早段训练和09:41数据拟合。随后新增、未参与训练的设备时钟epoch上，1秒位移RMSE6.758mm、3秒7.772mm，1秒最大误差52.99mm；另一个50秒重放最终误差39.63mm。不存在“所有场景50秒只有2.6mm”的精度保证。

## 短时姿态/速度ARX

current-context-model.json为4Hz、lag=4、alpha=0.0001。状态为：

1. 记录融合pitch减记录O，单位rad；O不是独立真实竖直。
2. 过去250ms的编码器相对区间平均速度，单位名义m/s。

初始化4个历史状态及3个历史STEP速度；每步提供当前命令，预测下一状态。名义速度由Hz乘0.0000625得到。source/sampled_model.py只依赖NumPy，可离线运行。

```powershell
python source/sampled_model.py --model current-context-model.json --inputs portable-example-input.json --output diagnostic-output.csv
```

portable-example-input/output和portable-parity.json用于接口复现。其200步演示会暴露长时漂移，不能当作可靠模拟轨迹：原50秒位移偏差555.75mm，后来未训练epoch的50秒偏差−478.66mm；姿态也漂移。JSON已标记long_rollout_approved=false。该候选只保留作已测试工况的短窗口研究，不用于长期仿真或实车控制参数确定。

## 验证层级

- 旧模型首次新记录检验：不重拟合的日期/工况迁移。
- 时间分块和jog分组：同文件探索性更新，后者离线训练可使用测试组前后其他数据。
- 后来追加epoch：候选及gain锁定后才抓取和查看，完全未参与拟合；存在时钟重置，固件和人工接触身份不完整。

后续新增数据没有自动用于再训练。各模型、基线、原始快照与失败结果均单独保留，完整指标见REPORT.md。
