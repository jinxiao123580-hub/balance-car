# 低采样与噪声对弱形式物理系数的影响

本轮新增1000次系数拟合，结果显示低采样积分和观测扰动会显著改变系数。所有30种子、窗口和失败符号均保留，没有选取更有利的窗口重新拟合。

具体例子：频率均低于4Hz Nyquist界限时，4Hz无噪声合并窗口得到a=29.805而真值为45；10Hz同条件为44.874。因此不能把所有偏差都归因于高频混叠。

在0.7/1.3/2.3Hz频谱、3秒单窗口下，只对位置作10800count/m量化，10Hz的a从无量化45.081变为−4.955，4Hz从47.595变为−10.048。2.3Hz低于10Hz采样的Nyquist频率，故10Hz这例也不能归因于采样混叠。窗口积分改变了频率权重，微小观测扰动仍可能严重改变回归系数；满秩并不足以保证恢复。

全部单窗口和重复中有196次非正a；其中包含重叠窗口设定与固定量化案例，不是196次独立实机失败。但本轮所有合并1/2/3秒窗口的a仍为正，包括人工噪声案例。因此尚未重现真实10Hz合并窗口的负a，不能据此宣布已找到实测异常原因，也不能直接用这里的偏差校正真实参数。

这个结果支持保留“物理方程一致性尚未通过”的结论，并要求后续对原生采样、各积分支持和观测定义同时做敏感性检查。没有将某个更有利的合成窗口选为实车默认方法。

已知真值a=45 s⁻²、b=3 s⁻¹、c=16 m⁻¹，沿用此前单元检查中的解析正弦机械轨迹，扩展到原生日志的4Hz/10Hz。100Hz无噪声作为数值参考，全部系数在0.5%容差内恢复。协议在拟合前保存。

两组频谱分别为0.4/0.7/1.3Hz和0.7/1.3/2.3Hz；后者2.3Hz超过4Hz采样的Nyquist频率。没有抗混叠滤波或插值。每组姿态由振幅0.02/0.01/0.005rad的正弦叠加，加固定角偏置；位置按同一动力学方程解析构造，并叠加匀速漂移。固定偏置由整个合成记录中心化消去。

观测分为精确、仅10800count/m位置量化、0.03°角噪声+1count位置噪声及量化、0.15°角噪声+1count位置噪声及量化。噪声均为人工独立高斯假设，不能当作实测噪声水平。噪声重复各30次，相同种子从400Hz母网格抽取到4/10Hz。

| 频谱 | Hz | 观测 | 支持(s) | a中位数 | a最小–最大 | a≤0 / 重复数 |
|---|---|---|---|---|---|---|
| below_both_nyquist | 4 | exact | 1.0 | 31.229 | 31.229–31.229 | 0/1 |
| below_both_nyquist | 4 | exact | 2.0 | 43.914 | 43.914–43.914 | 0/1 |
| below_both_nyquist | 4 | exact | 3.0 | 45.171 | 45.171–45.171 | 0/1 |
| below_both_nyquist | 4 | exact | pooled | 29.805 | 29.805–29.805 | 0/1 |
| below_both_nyquist | 4 | larger_assumed_noise | 1.0 | 16.757 | 12.203–21.335 | 0/30 |
| below_both_nyquist | 4 | larger_assumed_noise | 2.0 | 8.329 | 3.441–11.359 | 0/30 |
| below_both_nyquist | 4 | larger_assumed_noise | 3.0 | 0.065 | -1.321–1.284 | 14/30 |
| below_both_nyquist | 4 | larger_assumed_noise | pooled | 13.788 | 10.296–17.407 | 0/30 |
| below_both_nyquist | 4 | quantized | 1.0 | 30.707 | 30.707–30.707 | 0/1 |
| below_both_nyquist | 4 | quantized | 2.0 | 43.960 | 43.960–43.960 | 0/1 |
| below_both_nyquist | 4 | quantized | 3.0 | 45.130 | 45.130–45.130 | 0/1 |
| below_both_nyquist | 4 | quantized | pooled | 29.392 | 29.392–29.392 | 0/1 |
| below_both_nyquist | 4 | small_assumed_noise | 1.0 | 27.272 | 25.598–29.683 | 0/30 |
| below_both_nyquist | 4 | small_assumed_noise | 2.0 | 37.929 | 33.815–40.805 | 0/30 |
| below_both_nyquist | 4 | small_assumed_noise | 3.0 | 24.817 | 20.324–29.161 | 0/30 |
| below_both_nyquist | 4 | small_assumed_noise | pooled | 26.299 | 24.919–28.089 | 0/30 |
| below_both_nyquist | 10 | exact | 1.0 | 44.755 | 44.755–44.755 | 0/1 |
| below_both_nyquist | 10 | exact | 2.0 | 44.976 | 44.976–44.976 | 0/1 |
| below_both_nyquist | 10 | exact | 3.0 | 45.004 | 45.004–45.004 | 0/1 |
| below_both_nyquist | 10 | exact | pooled | 44.874 | 44.874–44.874 | 0/1 |
| below_both_nyquist | 10 | larger_assumed_noise | 1.0 | 29.051 | 24.525–33.867 | 0/30 |
| below_both_nyquist | 10 | larger_assumed_noise | 2.0 | 18.417 | 14.669–23.654 | 0/30 |
| below_both_nyquist | 10 | larger_assumed_noise | 3.0 | 3.122 | 1.508–6.708 | 0/30 |
| below_both_nyquist | 10 | larger_assumed_noise | pooled | 27.068 | 23.560–31.302 | 0/30 |
| below_both_nyquist | 10 | quantized | 1.0 | 44.372 | 44.372–44.372 | 0/1 |
| below_both_nyquist | 10 | quantized | 2.0 | 45.300 | 45.300–45.300 | 0/1 |
| below_both_nyquist | 10 | quantized | 3.0 | 45.346 | 45.346–45.346 | 0/1 |
| below_both_nyquist | 10 | quantized | pooled | 44.576 | 44.576–44.576 | 0/1 |
| below_both_nyquist | 10 | small_assumed_noise | 1.0 | 41.726 | 38.959–44.363 | 0/30 |
| below_both_nyquist | 10 | small_assumed_noise | 2.0 | 41.621 | 40.437–44.850 | 0/30 |
| below_both_nyquist | 10 | small_assumed_noise | 3.0 | 33.634 | 28.936–38.419 | 0/30 |
| below_both_nyquist | 10 | small_assumed_noise | pooled | 41.890 | 39.288–44.422 | 0/30 |
| below_both_nyquist | 100 | exact | 1.0 | 45.000 | 45.000–45.000 | 0/1 |
| below_both_nyquist | 100 | exact | 2.0 | 45.000 | 45.000–45.000 | 0/1 |
| below_both_nyquist | 100 | exact | 3.0 | 45.000 | 45.000–45.000 | 0/1 |
| below_both_nyquist | 100 | exact | pooled | 45.000 | 45.000–45.000 | 0/1 |
| includes_4hz_alias | 4 | exact | 1.0 | 33.265 | 33.265–33.265 | 0/1 |
| includes_4hz_alias | 4 | exact | 2.0 | 47.155 | 47.155–47.155 | 0/1 |
| includes_4hz_alias | 4 | exact | 3.0 | 47.595 | 47.595–47.595 | 0/1 |
| includes_4hz_alias | 4 | exact | pooled | 34.135 | 34.135–34.135 | 0/1 |
| includes_4hz_alias | 4 | larger_assumed_noise | 1.0 | 21.843 | 17.504–26.915 | 0/30 |
| includes_4hz_alias | 4 | larger_assumed_noise | 2.0 | -5.531 | -7.822–-3.447 | 30/30 |
| includes_4hz_alias | 4 | larger_assumed_noise | 3.0 | -2.763 | -3.794–-1.733 | 30/30 |
| includes_4hz_alias | 4 | larger_assumed_noise | pooled | 19.540 | 15.337–24.639 | 0/30 |
| includes_4hz_alias | 4 | quantized | 1.0 | 33.197 | 33.197–33.197 | 0/1 |
| includes_4hz_alias | 4 | quantized | 2.0 | 45.796 | 45.796–45.796 | 0/1 |
| includes_4hz_alias | 4 | quantized | 3.0 | -10.048 | -10.048–-10.048 | 1/1 |
| includes_4hz_alias | 4 | quantized | pooled | 34.063 | 34.063–34.063 | 0/1 |
| includes_4hz_alias | 4 | small_assumed_noise | 1.0 | 30.882 | 28.398–33.587 | 0/30 |
| includes_4hz_alias | 4 | small_assumed_noise | 2.0 | 3.063 | 0.297–7.093 | 0/30 |
| includes_4hz_alias | 4 | small_assumed_noise | 3.0 | -3.449 | -5.573–-1.969 | 30/30 |
| includes_4hz_alias | 4 | small_assumed_noise | pooled | 31.502 | 28.967–34.209 | 0/30 |
| includes_4hz_alias | 10 | exact | 1.0 | 44.815 | 44.815–44.815 | 0/1 |
| includes_4hz_alias | 10 | exact | 2.0 | 45.051 | 45.051–45.051 | 0/1 |
| includes_4hz_alias | 10 | exact | 3.0 | 45.081 | 45.081–45.081 | 0/1 |
| includes_4hz_alias | 10 | exact | pooled | 44.846 | 44.846–44.846 | 0/1 |
| includes_4hz_alias | 10 | larger_assumed_noise | 1.0 | 31.388 | 26.818–35.057 | 0/30 |
| includes_4hz_alias | 10 | larger_assumed_noise | 2.0 | -4.136 | -5.466–-2.781 | 30/30 |
| includes_4hz_alias | 10 | larger_assumed_noise | 3.0 | -2.634 | -3.918–-1.854 | 30/30 |
| includes_4hz_alias | 10 | larger_assumed_noise | pooled | 27.709 | 23.994–30.984 | 0/30 |
| includes_4hz_alias | 10 | quantized | 1.0 | 43.994 | 43.994–43.994 | 0/1 |
| includes_4hz_alias | 10 | quantized | 2.0 | 43.667 | 43.667–43.667 | 0/1 |
| includes_4hz_alias | 10 | quantized | 3.0 | -4.955 | -4.955–-4.955 | 1/1 |
| includes_4hz_alias | 10 | quantized | pooled | 44.024 | 44.024–44.024 | 0/1 |
| includes_4hz_alias | 10 | small_assumed_noise | 1.0 | 42.761 | 40.279–43.922 | 0/30 |
| includes_4hz_alias | 10 | small_assumed_noise | 2.0 | 14.722 | 12.349–19.912 | 0/30 |
| includes_4hz_alias | 10 | small_assumed_noise | 3.0 | -3.235 | -5.472–-2.311 | 30/30 |
| includes_4hz_alias | 10 | small_assumed_noise | pooled | 42.521 | 40.104–43.607 | 0/30 |
| includes_4hz_alias | 100 | exact | 1.0 | 45.000 | 45.000–45.000 | 0/1 |
| includes_4hz_alias | 100 | exact | 2.0 | 45.000 | 45.000–45.000 | 0/1 |
| includes_4hz_alias | 100 | exact | 3.0 | 45.000 | 45.000–45.000 | 0/1 |
| includes_4hz_alias | 100 | exact | pooled | 45.000 | 45.000–45.000 | 0/1 |

原生低采样检查中，196次拟合得到非正a（总992次支持/重复组合；重叠支持不算独立试验）。完整b/c、条件数、秩和残差均保存在results.json，没有因符号不符而删去。

该实验只说明所列信号、采样、积分支持和噪声设定下的方法偏差。即使没有噪声，离散积分也可能偏离连续积分恒等式；矩阵满秩不保证物理系数正确。低残差同样不能直接证明恢复真值。

不得据此断言真实日志的负a就是噪声或混叠造成，也不得用合成偏差直接校正实车参数。真实数据还包含姿态滤波动态、闭环相关性、未知外力、坐标/标定与输入保持等差异。本轮没有将融合角逆推成400Hz真值，没有选出实车去噪器或修改物理先验。

复现：软件目录weak_sampling_study.py；现有输出被保护，不覆盖旧实验。source/保存执行时脚本与weak_form依赖，protocol.json给出解析构造、全部种子和源码哈希。重复噪声范围是这些人工情景的经验范围，不是实车参数置信区间。
