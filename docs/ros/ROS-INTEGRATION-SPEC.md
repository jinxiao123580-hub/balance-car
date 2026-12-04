# ROS 接入规格 v0.2 —— STM32 两轮步进自平衡车 × Jetson Nano × ROS 1 Melodic

| 属性 | 内容 |
| --- | --- |
| 文档编号 | `PH-ROS-SPEC-V0` |
| 版本 | **v0.2（草案，未冻结）** |
| 日期 | 2026-11-25，Asia/Shanghai |
| 版本记录 | **v0.2 2026-11-25：改 ROS1 Melodic 主线**（平台实测 Ubuntu 18.04.6 / JetPack 4.6 / arm64；删除 Docker Humble 主线，ROS 2 迁移移入附录 B） |
| 状态 | 规格/契约文档；**只写文档**，不改固件、不烧录、不连车 |
| 目标平台 | **Jetson Nano（ARM64 / Linux）+ ROS 1 Melodic（原生 apt）**（平台已实测确认；Melodic 2023-05 已 EOL，局域网科研用途） |
| 固件依据 | 工作区固件源码（任务卡记录固件提交 `a83da61`，**尚未烧录**，电池没电；仓库 HEAD `a162b2c` 为文档提交） |
| 通讯链路 | **有线串口（推荐）**；BLE 仅作调试旁路 |
| 上游文档 | `docs/refactor/SPEC-sign-convention.md`（符号基准）、`docs/validation/analysis/20261113-ROS-PLAN-JETSON.md`（Jetson 链路 bring-up）、`software/ros/`（既有 Python 桥接骨架） |
| 任务卡 | `task-16` |

> **v0.2 主线变更提示**：本文按 **ROS 1 Melodic（`rospy` / catkin / `.launch` XML / 无 QoS）** 写。所有 ROS 2（`rclpy` / Humble / Docker）内容已从正文移除，仅在**附录 B** 保留“未来迁移”说明。§5 链路方案与 §6 二进制协议**与 ROS 版本无关，保持不变**。


## 0. 标注约定与阅读方式

本文每条结论按可靠性分三档，**不得把【未验证】当事实用**：

| 标记 | 含义 |
| --- | --- |
| 【可证】 | 直接引用当前仓库源码/注释/已有日志可以核对 |
| 【未验证】 | 工程推断、草案或历史文档结论，**没有在当前固件上上机验证** |
| 【待确认】 | 需要用户/现场决定，规格不写死 |

额外约定：

- 本文所有编码器量沿用固件内部单位：`count`、`count/50ms`；只在 ROS 边界换算成 SI。
- 固件“列 N”一律指 D 帧去掉前导 `D,` 之后的**第 N 个数值字段（1 起）**；`telemetry.cpp` 行内注释里的旧编号 `1..48` 对应“列 2..49”，两套编号不要混用【可证：`panel/telemetry.cpp:166-173`】。
- 本文不实现任何东西；所有“建议命令/草案代码”都是待实现内容。

---

## 1. 目标平台与版本假设（**已确认**：Jetson Nano / JetPack 4.6 / Ubuntu 18.04 / arm64）

### 1.1 结论先行（平台已确认，不再“二选一”）

用户实测输出（2026-11-25）：

```text
Operating System: Ubuntu 18.04.6 LTS
Kernel:           4.9.253-tegra
Architecture:     arm64
Static hostname:  aaa-desktop
```

⇒ 判定：**Jetson Nano 原版 + JetPack 4.6 / L4T 32.7.x（Ubuntu 18.04.6）/ arm64**。

1. 18.04 的官方配套是 **ROS 1 Melodic Morenia**：**可以直接 `sudo apt install ros-melodic-ros-base`**，不需要 Docker、不需要改内核。
2. Melodic 已于 **2023-05 EOL**（官方不再发安全更新/重建）；`packages.ros.org` 的 `bionic` 源**目前仍可 apt 安装**【未验证长期可用性】。**局域网科研用途可接受**；车/Jetson 不暴露公网、不做对外服务。
3. 节点 = **Python 3.6 `rospy` + 串口（`python3-serial`）**。宿主 Python 3.6 **就是** Melodic 的 Python，直接在宿主机跑，**不需要容器**。
4. 不需要 GPU/CUDA；Nano 4 GB 跑 `roscore` + 单节点足够。
5. **ROS 2（Humble）不是本车路径**：Humble 要求 22.04，18.04 装不了。未来迁移见**附录 B**（需 22.04 或 Docker；桥接/协议逻辑可复用）。
6. 【未验证】Melodic 在 Jetson arm64 上的 deb 依赖完整性；源长期可用性。

### 1.2 版本矩阵（第 1 行 = 现场实测）

| 现场实际 | Ubuntu | 官方配套 ROS | 结论 |
| --- | --- | --- | --- |
| **JetPack 4.6.x（Jetson Nano 原版，L4T 32.7.x）← 现场实测** | **18.04.6** | **ROS 1 Melodic（原生 apt）** | ✅ **采用（本文主线）** |
| JetPack 5.x（Xavier NX / Orin Nano/NX） | 20.04 | ROS 1 Noetic | 不适用本车 |
| JetPack 6.x（仅 Orin） | 22.04 | ROS 2 Humble | 不适用本车；迁移见附录 B |

依据：

- ROS Melodic 安装页（Ubuntu 18.04）：<http://wiki.ros.org/melodic/Installation/Ubuntu>
- ROS 发行版与 EOL 状态：<http://wiki.ros.org/Distributions>（Melodic EOL 2023-05）
- JetPack 4.6 Release Notes（Ubuntu 18.04）：<https://docs.nvidia.com/jetson/jetpack/4.6/release-notes/index.html>

> 平台已确认，正文不再有“原生 / Docker”分叉；**ROS 2 只出现在版本矩阵与附录 B（迁移）**。



### 1.3 现场核验清单（平台已确认，剩下的是 ROS 安装与串口）

**已确认（2026-11-25 用户实测，作为唯一依据）**：

| 项 | 实测值 | 判定 |
| --- | --- | --- |
| OS | Ubuntu 18.04.6 LTS | 18.04 的官方 ROS 1 发行版 = **Melodic Morenia** |
| Kernel | 4.9.253-tegra | JetPack 4.6 / L4T 32.7.x |
| Arch | arm64 | Melodic 官方提供 arm64 deb |
| Hostname | aaa-desktop | — |
| 磁盘 | `/` 可用 **93 GB** | 装 Melodic（约 1–2 GB）+ rosbag/日志余量充足 |
| ROS 现状 | **`/opt/ros` 为空** | **Melodic 未安装**，需按 §1.4 安装 |

（以上均为用户 2026-11-25 现场输出，作为唯一依据。）

仍需跑（结果留档）：

```bash
# ① 平台复核
grep PRETTY_NAME /etc/os-release; uname -m; uname -r
cat /etc/nv_tegra_release 2>/dev/null | head -1

# ② ROS Melodic 是否已装 / 能不能装
ls -d /opt/ros/melodic 2>/dev/null
printenv ROS_DISTRO                       # 期望：melodic（为空 = 没 source 或没装）
python3 -c "import rospy; print('rospy OK')"     # 能 import 才算能跑节点
apt-cache policy ros-melodic-ros-base 2>/dev/null | head -8   # 有 Candidate 才能装

# ③ 串口设备与权限
ls -l /dev/ttyUSB* /dev/ttyACM* /dev/ttyTHS* 2>/dev/null
lsusb
id | tr ',' '\n' | grep -E 'dialout|tty'
```

**分支判定**：

| 判定 | 走法 |
| --- | --- |
| `/opt/ros/melodic` 存在且 `import rospy` 成功 | 跳过安装，直接做 §1.5 环境自检 |
| 没有 `/opt/ros/melodic`，但 `apt-cache policy` 有 Candidate | 按 §1.4 apt 安装 `ros-melodic-ros-base` |
| `apt-cache policy` 无 Candidate | 先加 `packages.ros.org/ros/ubuntu bionic` 源与 key（§1.4 第 1 步） |
| 串口设备不存在/权限不足 | 先解决硬件与 `dialout`（§5.5），再谈节点 |

### 1.4 安装路径（主线：**原生 ROS 1 Melodic**）

> 18.04 的官方配套是 **ROS Melodic Morenia**。Melodic **已于 2023-05 EOL**：官方不再发安全更新/重建；但 `packages.ros.org` 的 `bionic` 源**目前仍可 apt 安装**（【未验证】长期可用性，实施时以 `apt-cache policy` 实际输出为准）。**局域网科研用途、不暴露公网**可接受该风险；不要把车/Jetson 暴露到不可信网络，也不要用 Melodic 做对外服务。

**A. 官方源（优先；外网可达时）**

```bash
# 1) 源与 key（bionic = Melodic）
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" > /etc/apt/sources.list.d/ros-latest.list'
sudo apt-key adv --keyserver 'hkp://keyserver.ubuntu.com:80' \
  --recv-key C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654
sudo apt update

# 2) 只要 ROS 1 基础包（不需要桌面/仿真）
sudo apt install -y ros-melodic-ros-base

# 3) 环境变量（写进 ~/.bashrc，或每条命令前手动 source）
echo "source /opt/ros/melodic/setup.bash" >> ~/.bashrc
source /opt/ros/melodic/setup.bash
printenv ROS_DISTRO                  # 期望：melodic

# 4) 本规格用到的消息/服务/工具（ros-base 通常已含 std_msgs/sensor_msgs/nav_msgs/geometry_msgs/std_srvs）
sudo apt install -y ros-melodic-tf2-ros ros-melodic-tf ros-melodic-robot-state-publisher \
  ros-melodic-urdf ros-melodic-xacro ros-melodic-rosbag

# 5) 可选：catkin 工作区（只有把节点做成 catkin 包时才需要；v0 用 python3 脚本直接跑，见 §8.7）
sudo apt install -y python3-catkin-pkg python3-rosdep
mkdir -p ~/catkin_ws/src && cd ~/catkin_ws && catkin_make
```

**B. 清华镜像（室内网/`packages.ros.org` 不通时；换掉 A 的第 1 步即可）**

```bash
# 1) 镜像源（bionic = Melodic）
sudo sh -c '. /etc/lsb-release && echo "deb http://mirrors.tuna.tsinghua.edu.cn/ros/ubuntu/ $DISTRIB_CODENAME main" > /etc/apt/sources.list.d/ros-latest.list'
# key 与官方一致（若 keyserver 也不通，可从镜像/内网导入同一 key）
sudo apt-key adv --keyserver 'hkp://keyserver.ubuntu.com:80' \
  --recv-key C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654
sudo apt update

# 2) 之后与 A 的第 2~5 步完全相同
sudo apt install -y ros-melodic-ros-base
```

> 【未验证】清华镜像当前是否仍同步 `ros/ubuntu` 的 `bionic` 索引（EOL 发行版镜像可能滞后/下架）；以 `apt-get update` 输出与 `apt-cache policy ros-melodic-ros-base` 的 Candidate 为准。
> 若 A、B 都不通：先解决内网代理/镜像白名单；仍不行再考虑**离线 deb 缓存**（另一台同架构机器 `apt-get install --download-only` 后 `dpkg -i`）或**附录 B**（ROS 2，需 22.04/Docker）——不要为此改平台主线。
> 依据（镜像用法）：<https://mirrors.tuna.tsinghua.edu.cn/help/ros/>；官方安装页：<http://wiki.ros.org/melodic/Installation/Ubuntu>。

要点：

- **宿主 `python3.6` 就是 ROS Melodic 的 Python**，`rospy` 直接可用（与 ROS 2 相反，不需要容器）。
- 发行版 `melodic` 固定，记录到实施记录；**不要**再装 ROS 2 或混用源。
- **网络可能受限**：室内网/校园网常见 `packages.ros.org` 不通 → 用 A/B 两套源二选一；`apt-key` 在 18.04 可用但已 deprecated（会打印警告，不影响）。
- 依据：<http://wiki.ros.org/melodic/Installation/Ubuntu>、<http://wiki.ros.org/Distributions>（EOL 状态）、<https://mirrors.tuna.tsinghua.edu.cn/help/ros/>（镜像）。
- 【未验证】Jetson Nano（Tegra X1）上 `ros-melodic-ros-base` 的 arm64 依赖完整性（Melodic 官方支持 arm64；若冲突先 `sudo apt -f install`）。
- **Docker 路线已放弃**：18.04 原生就能装 Melodic，Docker 只会增加串口直通/维护成本。未来要上 ROS 2 的迁移路径见**附录 B**。

### 1.5 环境自检清单（R1 之前跑完）

| # | 检查 | 命令 | 期望/处理 |
| ---: | --- | --- | --- |
| 1 | roscore 能起 | 另开终端 `roscore` | 打印 `started core service`；失败查 `ROS_MASTER_URI`（默认 `http://localhost:11311`）与端口占用 |
| 2 | 核心工具 | `rosversion -d`、`rostopic list` | `melodic`；能列出话题 |
| 3 | rospy 可用 | `python3 -c "import rospy; print(rospy.__file__)"` | 打印路径（**宿主 python3.6 可直接跑 rospy**） |
| 4 | 串口库 | `python3 -c "import serial; print(serial.__version__)"` | 有版本号；没有则 `sudo apt install -y python3-serial`（宿主只做自检，正式节点用容器外同样的 pyserial 亦可） |
| 5 | 串口设备 | `ls -l /dev/ttyUSB*`；`lsusb` | 存在且属主组 `dialout`；见 §5.5 |
| 6 | 磁盘 | `df -h /` | 可用 ≥2 GB（`ros-melodic-ros-base` 约 1–2 GB） |
| 7 | 时间 | `date` | 多机/rosbag/tf 前保证时钟一致（Nano 无 RTC 时先同步 NTP） |

### 1.6 资源与供电注意（Nano 特有）

| 项 | 数值/要求 | 说明 |
| --- | --- | --- |
| 内存 | 4 GB（Nano 4GB）；ROS 1 单节点 + rospy 常驻约 100–300 MB【未验证】 | 够用；不要同时开 rviz/Gazebo |
| 供电 | Jetson Nano 官方要求 5 V / 4 A（barrel jack）或 5 V / 2.5 A（micro-USB） | 车体电池电压未知【待确认】，需单独 DC-DC，**不要**从 STM32 板取电 |
| 散热 | 无风扇会降频 | 不影响串口桥，但影响 `rostopic hz` 观感 |
| 启动 | 本规格**不设开机自启**（项目约定：后台进程默认零自启） | 交付时给手动启动命令（含 `roscore` + 节点） |

### 1.7 本节未决项

1. 【待确认】Melodic 的 `bionic` 源在本机是否仍有可装版本（§1.3 第 ②/§1.4）。
2. 【待确认】串口硬件：USB-TTL 适配器型号 / VID:PID（决定 udev 规则与 `/dev/ttyUSB*` 名字）。
3. 【待确认】Jetson 供电方案（车上有无 5 V/4 A 稳压）。
4. 【待确认】节点是否做成 catkin 包（影响 launch 与构建步骤；v0 默认**不建包**，python3 直接跑）。

---

## 2. 前置门控（ROS 接入的硬条件）

> 原则：**没过的门控不许用“软件补偿”绕过**。R1 只读 + 离线回放可以在门控未全过时进行；R2 及以后必须全过。

| 门控 | 判据（可复核） | 证据来源 | 状态 |
| --- | --- | --- | --- |
| **G0 固件已烧录且版本可追溯** | `?` 回显 `FW=` 与实施记录一致；`!` 回显可用 | 任务卡记录固件 `a83da61` **尚未烧录** | ❌ 未过（电池没电） |
| **G1 符号基准** | `core/cfg.h` 的 `BODY_FORWARD_SIGN` 已按 `SPEC-sign-convention.md §2` **物理标定**（`^ ±1°` 看位移方向），且 `!` 回显 `signChain2 ... interface_expect=+pos(backward) => OK` | `panel/cmd.cpp:357-398`【可证】 | ❌ 当前 `BODY_FORWARD_SIGN=-1` 为**标定前占位值**（`core/cfg.h:237-246` 注释写明“标定前取 -1”）【可证】 |
| **G2 SP 方向与位移可复现** | `SP +8` 2 s → **后退（+pos）≥5 mm**；停 3 s；`SP -8` 2 s → **前进（−pos）≥5 mm**；重复 3 次方向一致 | `SPEC-sign-convention.md §2` 验收条款 | ❌ 未验证 |
| **G3 SP 0 静置稳定** | `SP 0`、静置 20 s：摆幅 ≤10 mm、稳态 \|Δ\| ≤1.0°、无单边漂移 | 同上 | ❌ 未验证 |
| **G4 编码器可信** | D 帧列 62（信任门后来源）=`0`（双路可信）连续 ≥60 s；列 41 与 62 不冲突 | `cfg.h:294-308` 记录二号编码器曾整段无脉冲【可证】 | ❌ 未验证 |
| **G5 链路质量** | 有线：5 min 内**零 CRC 错、零丢帧超阈值（<0.1%）**；回环自检通过 | 本文 §5.5/§6 | ❌ 未实施 |
| **G6 ROS 侧就绪** | §1.5 环境自检通过；`/imu` 时间戳单调、无 NaN；`rostopic hz` 达目标速率 ±10% | 本文 §8 | ❌ 未开始 |

**门控与阶段的关系**：

- G0–G3 未过 → 只允许 **R1（只读 + 离线回放）**；禁止任何会驱动电机的动作。
- G0–G4 全过 + G5 有线链路可用 → 才允许 **R2**；R2 首次必须**轮子架空**。
- G5 的 BLE 分支不参与 R2 门控（BLE 只作调试）。

---

## 3. 接口契约冻结（v0）

> 这一节是“上层可以依赖什么”的合同。**冻结项**变更 = 需要新版规格 + 回归；**调试项**随时可变；**禁止项** ROS 节点不许碰。

### 3.1 传输层契约（冻结）

| 项 | 约定 | 依据 |
| --- | --- | --- |
| 物理层 | 3.3 V TTL UART；8N1；无流控；共地 | `core/cfg.h:92-94`（9600）；v1 建议 115200 |
| 命令编码 | 单行 ASCII 文本，`\n` 或 `\r` 结束；允许前导空格、大小写混用 | `panel/cmd.cpp:143-158`【可证】 |
| 单行上限 | 47 个可见字符；**超长整行丢弃**（不会截断后执行） | `cmd.cpp:14-19, 152-157`【可证】 |
| 值格式 | 十进制浮点；值内部的空格/TAB 会被剔除（`SP 1 2` ≡ `SP 12`）；`NaN/Inf` 被区间判定拦截 | `cmd.cpp:72-84`【可证】 |
| 应答 | 命令回显以文本行返回（`SP ok …` / `MS ok …` / `PAR: …` / `ERR:…`）；回显与遥测共用同一发送队列 | `cmd.h:70-77`【可证】 |
| 遥测帧 | `D,` 74 个数值字段（1 Hz）；`G,` 8 个数值字段（4 Hz）；**格式串一个字符都不许动** | `telemetry.cpp:163-173, 251-336`【可证】 |
| 编码 | UTF-8 兼容 ASCII；出现非 ASCII 视为链路噪声 | 【未验证】 |

### 3.2 命令契约表

稳定性分级：

- **F（冻结）**：ROS 节点可依赖；改语义必须升版。
- **D（调试）**：允许人工/调参脚本使用，**不许自动化节点依赖**。
- **X（禁止）**：ROS 节点不得发送（会破坏平衡/参数/持久化）。

| 命令 | 语义 | 单位/范围 | RAM/Flash | 分级 | 备注 |
| --- | --- | --- | --- | --- | --- |
| `SP <v>` | 目标速度（**唯一速度入口**） | `count/50ms`；内部钳 `±MS`；**接口 SP>0 = 后退** | RAM-only | **F** | 入口取反写入内部 `speedCmd = -v`（唯一取反点）；`SP=±8` 是速度环饱和临界点（`\|K\|=0.10, N=0.8°`）【可证：`cmd.cpp:85-96`】 |
| `MS <v>` | 速度指令总上限 `MAX_TARGET_FORWARD_SPEED` | `count/50ms`；钳 `[0.5, 60]`；默认 **30** | RAM-only（**上电回 30**） | **F** | 改小会把现有 `SP` 立即拉回范围内【可证：`cmd.cpp:97-111`】 |
| `?` | 参数回显 `PAR:` + `JOGCFG` 两行 | — | 只读 | **F** | 解析按 `KEY=VALUE`，不要依赖顺序；含 `SP=`（接口语义）、`SV=`、`MS=`【可证：`cmd.cpp:194-284`】 |
| `!`（无值） | 诊断信息（多行） | — | 只读 | **F** | 含 `signChain` / `signChain2` / `speedTauS` / TMC 状态等；**G1 门控证据来自这里**【可证：`cmd.cpp:285-408`】 |
| `K <v>` | 速度环 P（= 22 项参数） | `deg per (count/50ms)`；**必须 >0**（负值=正反馈） | RAM→`SAVE` 入 flash | D | 与 `SV` 是同一变量（历史重复）【可证：`cmd.h:16-25`】 |
| `I <v>` | 速度环 I | 同量纲 | RAM→flash | D | 建议保持 0 |
| `N <v>` | 速度修正角上限 | `deg`；0.8 是稳定边界（N=2.0 翻车） | RAM→flash | D | 【可证：`cfg.h:143-151`】 |
| `X <v>` | 位置环 P（运动控制 v2 开关：`X>0.0001` 生效） | `(count/50ms)/count` | RAM→flash | D | `X=0` 回退旧路径【可证：`cascade.cpp:240-256`】 |
| `Y <v>` | 位置环修正量上限 | `count/50ms` | RAM→flash | D | 不是目标速度上限 |
| `M <v>` | 位置死区 | `count` | RAM→flash | D | |
| `SAVE` / `LOAD` / `DEF` | 写 flash / 载入 flash / 恢复编译默认 | — | Flash | X（运动中） | `SAVE` 写 flash 需 ~ms 级阻塞风险【未验证】；只在停车、架空时人工执行 |
| `SV <v>` | 速度环 P（同 `K`，走两字母通路） | `deg per (count/50ms)`，钳 ±0.5 | RAM（**不经 dirty 标记**） | D | 改完 `SAVED` 仍显示旧值【可证：`cmd.h:20-24`】 |
| `EG <v>` | `^` 手动通路误差增益 | `deg per (count/50ms)`，钳 [0,0.15] | RAM-only | D | 与 SP 通路无关 |
| `P/D/O/Z/L/S/R/B/H/W/J/E/F/G/T/U` | 直立/限幅/外环参数 | 见 `?` 回显量纲 | RAM→flash | X | ROS 节点不得改；人工调参走 BLE 面板 |
| `V <v>` | 手动转向 STEP 频率 | `Hz`（**非标定偏航率**） | RAM-only | D | 转向环当前关闭（T=U=0） |
| `C <v>` | 捕获当前位置为目标 | `count` | RAM | D | |
| `^ <diffHz>,<gear>` | 手动通路（差速 + 速度档位） | `diffHz` 5–300，默认 150；`gear` 0.5–2.0 | RAM | X | 历史文档记载有 **350 ms 无刷新自动回零**的看护（`docs/turning.md:18,70`；**当前代码未逐行核对，标【未验证】**）；**ROS 节点 v0 不使用** |
| `@` / `~` / `&` | 旧手动/点动帧 | — | RAM | X | 与 SP 通路互斥 |
| `ERR:*` | 错误回显 | — | — | F（可解析） | 例 `ERR:SP/SV/EG/MS need a number` |

### 3.3 `SP` 的量纲与饱和（写节点前必须背下来）

```text
接口：SP [count/50ms]        正 = 后退
内部：speedCmd = -SP         正 = 前进（与 vehicleSpeed 同号）
换算：1 count/50ms = 1.852 mm/s = 0.001852 m/s
      SP = v_mps / 0.001852 = 539.96 × v_mps
      例：v = +0.010 m/s（前进 10 mm/s）→ SP = -5.40
饱和：|SP| > 8 时速度环角修正打满 N=0.8°（K=0.10 下）→ 更大 SP 只是更长时间饱和，不产生更大稳态速度
默认上限：MS=30 count/50ms = 55.6 mm/s（**未标定前提下不要用满**）
```

【可证：`cmd.cpp:25-29, 85-96`；`telemetry.cpp:14-16`】

> **量纲陷阱**：`SP` 不是 mm/s，也不是“档位”。任何“把 m/s 直接当 SP 发”的代码都是错的（会放大 540 倍）。

### 3.4 遥测帧格式（冻结）

- D 帧：`D,<74 个整数>`，1 Hz，最长 896 B 行缓冲，超长整帧丢弃；发完清一次 250 ms 诊断窗【可证：`telemetry.cpp:251-309`】。
- G 帧：`G,<8 个整数>`，4 Hz，行缓冲 96 B；当前字段最长约 70 字符【可证：`telemetry.cpp:332-336`】。
- 数值一律是**整数**（`×100` / `×1000` 缩放），电脑端除回来；浮点截断而非四舍五入【未验证：`(int)` 强转 = 向零截断】。
- 列号/单位以 `telemetry.cpp` 文件头清单为**唯一权威**（见本文 §4）。

### 3.5 ROS 节点禁止操作清单

| 禁止 | 原因 |
| --- | --- |
| `SAVE` / `LOAD` / `DEF` | 运行中写 flash / 改参数集；只在人工维护时用 |
| `P D O Z L S R B H W J E F G T U` | 直接改平衡/限幅，等价于重调车；ROS 侧无对应安全模型 |
| `^` / `@` / `~` / `&` | 与 `SP` 通路互斥，且 `^` 有 350 ms 刷新看护，不适合 ROS 的异步节奏 |
| 连续高频发 `SP`（>50 Hz） | 固件命令行缓冲 48 B、`poll()` 每圈最多读 32 B；9600 下命令通道只有 ~160 B/s 余量【可证：`cmd.cpp:143-158`、`cfg.h:92-94`】；v1 二进制链路才放宽 |
| 任何换行注入/多行拼接 | 行协议会被拆成多条命令 |

### 3.6 版本演进规则（冻结）

1. **只能尾部加列**：D/G 帧列号永不重排；删除字段 → 列位保留填 `0`（现有先例：SPEC §5 删除直投通道后列 10/11/19/21/22 填 0）【可证：`telemetry.cpp:263-275`】。
2. **改变单位 = 破坏性变更**（必须升大版本 + 同步所有脚本）。
3. `SP` 接口极性（+ = 后退）**不得改**；要改只能新增命令（如 `SPF`）。
4. 二进制帧（§6）是**新链路**上的新增协议，不复用/不破坏 D/G。

---

## 4. 遥测映射表（D 帧 / G 帧 → ROS 消息）

> 权威来源：`software/firmware/src/panel/telemetry.cpp:163-336`。本节的“列 N”= 去掉 `D,` 后的第 N 个数值字段（1 起）。

### 4.1 单位、符号与换算总表

| 量 | 固件单位 | 换算 | 出处 |
| --- | --- | --- | --- |
| 编码器距离 | `count` | **10.8 count = 1 mm**；`mm = count / 10.8` | `telemetry.cpp:14-16`【可证】 |
| 位置字段 | `vehiclePosition×100`（0.01 count） | `mm = 原始 / 100 / 10.8 = 原始 / 1080` | `telemetry.h:12-14`【可证】 |
| 速度 | `count/50ms` | **1 count/50ms = 20 count/s = 1.852 mm/s**；`mm/s = 值 × 1.852` | `telemetry.cpp:15`、`cmd.h:26-30`【可证】 |
| 速度字段 | `vehicleSpeed×1000`（0.001 count/50ms） | `mm/s = 原始 / 1000 × 1.852`；`m/s = 原始 × 1.852e-6` | 同上【可证】 |
| STEP 频率 | `Hz` | **1 step = 1/16 微步 = 0.0625 mm** ⇒ `1 Hz = 0.0625 mm/s`；`1750 Hz ≈ 109 mm/s` | `cfg.h:391-393`、`software/ros/gframe.py:22-23`【可证/历史标定】 |
| 角度（×100 字段） | 0.01° | `deg = 原始 / 100` | `telemetry.cpp:169-170`【可证】 |
| 角速度（×100 字段） | 0.01°/s | `deg/s = 原始 / 100` | 同上【可证】 |
| 输出限幅 | `L=1750 Hz`（默认） | 极速 ≈109 mm/s（**实测标定口径，未在当前固件复核**） | `docs/parameters.md`【未验证】 |

**符号约定（必须整体照抄，不要局部改）**【可证：`panel/cmd.cpp:357-372`】：

```text
vehicleSpeed   正 = 前进（+ = forward）
vehiclePosition 正 = 后退（+ = backward，2026-11-19 位移口径）
speedCmd       正 = 前进（内部；SP 入口已取反）
SP（接口）      正 = 后退
```

因此 ROS 侧（REP-103，`x` 向前为正）：

```text
odom.x[m]   = -vehiclePosition_mm / 1000          # 位置取反！
odom.vx[m/s]= +vehicleSpeed_mmps  / 1000           # 速度不取反
cmd_vel.linear.x > 0  ⇒  SP = -539.96 × vx        # SP 取反
```

> 【未验证】`vehiclePosition` 的“+ = 后退”是 2026-11-19 的位移口径；`BODY_FORWARD_SIGN` 标定后必须用 `SP±8` 位移实验复核一次（G2 门控），复核前不要在 odom 里写死符号。

### 4.2 D 帧（1 Hz，74 个数值字段）逐列映射

“ROS 去向”列：`IMU`=sensor_msgs/Imu；`ODOM`=nav_msgs/Odometry；`STATE`=/balance_car/state；`—`=不发布（调试/保留）。

| 列 | 源码字段 | 原始缩放 | 单位 / 换算 | ROS 去向 |
| ---: | --- | --- | --- | --- |
| 1 | `millis` | 1 | ms；`t = ms/1000.0` s | 时间戳（所有消息） |
| 2 | `pitch` | ×100 | 0.01° Kalman 倾角 | IMU：orientation（绕 y） |
| 3 | `gyroPitchRate` | ×100 | 0.01°/s | IMU：angular_velocity.y |
| 4 | `targetBalanceAngle` | ×100 | 0.01° 目标平衡角 | STATE[3] |
| 5 | `balancePOutput` | 1 | Hz（直立 P 项） | — |
| 6 | `balanceDOutput` | 1 | Hz（直立 D 项） | — |
| 7 | `balanceOutput` | 1 | Hz（直立 PD 合计） | —（诊断；v0 `/state` 未占槽） |
| 8 | `speedAngleCorrection` | ×100 | 0.01°（速度环角修正） | —（诊断；v0 `/state` 未占槽） |
| 9 | `outerLoopAuthority` | ×1000 | 0.001（0~1 外环权限） | STATE[10] |
| 10 | 固定 0 | — | 已删除直投通道（列位保留） | — |
| 11 | 固定 0 | — | 同上（限幅后） | — |
| 12 | `positionSpeedTarget` | ×1000 | 0.001 count/50ms | —（诊断；v0 `/state` 未占槽） |
| 13 | `mixedBalanceOutput` | 1 | Hz（混合、限幅前） | — |
| 14 | `limitedBalanceOutput` | 1 | Hz（总限幅后、slew 前） | — |
| 15 | `finalBalanceOutput` | 1 | Hz（最终 STEP 频率） | STATE[8]；ODOM 不用 |
| 16 | `turnOutput` | 1 | Hz（转向环输出；T/U=0 时恒 0） | STATE[9] |
| 17 | `vehicleSpeed` | ×1000 | 0.001 count/50ms；×1.852 = mm/s | ODOM：twist.linear.x；STATE[4] |
| 18 | `rawVehicleSpeed` | ×1000 | 同上（编码器原始） | STATE[5]；ODOM 可选用它更“纯” |
| 19 | 固定 0 | — | 已删除预测通道 | — |
| 20 | `telemetrySpeedSnapshot100Hz` | ×1000 | 0.001 count/50ms（外环时刻快照） | — |
| 21 | 固定 0 | — | 已删除 | — |
| 22 | 固定 0 | — | 已删除 | — |
| 23 | `vehiclePosition` | ×100 | 0.01 count；`mm = /1080`；**正=后退** | ODOM：pose.position.x（**取反**）；STATE[6] |
| 24 | `positionError` | ×100 | 0.01 count | STATE[7] |
| 25 | `encoder1Count` | 1 | count（累计，int32 量级） | ODOM：轮 1 差速积分；STATE[11] |
| 26 | `encoder2Count` | 1 | count（累计） | ODOM：轮 2 差速积分；STATE[12] |
| 27 | `motor1LastCommandHz` | 1 | Hz（实际命令） | STATE[17] |
| 28 | `motor2LastCommandHz` | 1 | Hz | STATE[18] |
| 29 | `accPitch` | ×100 | 0.01°（加速度计角） | STATE[24] |
| 30 | `kalmanBias` | ×1000 | 0.001°/s | STATE[23] |
| 31 | `gyroIntegAngle` | ×100 | 0.01°（陀螺积分角） | IMU 可选（诊断） |
| 32 | `balanceAccelRawOutput` | 1 | Hz/update（10 ms） | — |
| 33 | `balanceAccelLimitedOutput` | 1 | Hz/update | — |
| 34 | `integratedMotorSpeedCommand` | 1 | Hz（积分后指令） | — |
| 35 | `speedError` | ×1000 | 0.001 count/50ms | — |
| 36 | `speedPContribution` | ×100 | 0.01° | — |
| 37 | `speedIContribution` | ×100 | 0.01° | — |
| 38 | `speedAngleUnclamped` | ×100 | 0.01°（N 限幅前） | — |
| 39 | `speedAngleLimited` | ×100 | 0.01°（N 限幅后） | — |
| 40 | `balanceAccelEffectiveLimit` | 1 | Hz/update | — |
| 41 | `rawSpeedEncoderMode` | 1 | 枚举 0=双路平均 1=仅 enc1 2=仅 enc2 | STATE[14] |
| 42 | `dynamicR` | ×1000 | 0.02~1.20（越大越不信 accPitch） | — |
| 43 | `accelMagnitudeError` | ×1000 | 0.001 g（`\|a\|-1g`） | — |
| 44 | `fallStopCount` | 1 | 次（倒地保护累计） | STATE[16]；可用于故障上报 |
| 45 | `telemGyroAbsMax` | ×100 | 0.01°/s（250 ms 窗内 max） | — |
| 46 | `telemAccPitchDevMax` | ×100 | 0.01°（窗内 max\|acc−gyroInt\|） | — |
| 47 | `telemBalHzAbsMax` | 1 | Hz（窗内 max\|balanceOutput\|） | — |
| 48 | `telemKalmanBiasMin` | ×1000 | 0.001°/s | — |
| 49 | `telemKalmanBiasMax` | ×1000 | 0.001°/s | — |
| 50 | `manualForward.requested` | ×1000 | **单位存疑**：`telemetry.cpp` 注释“0.001°”；`docs/turning.md:86` 旧文档“面板档位×1000，单位不是度” | STATE[19]；**未验证，R2 前现场对一次** |
| 51 | `manualForward.applied` | ×1000 | 同上 | STATE[20] |
| 52 | 固定 0 | — | `manualI1000` 自学习已移除，恒 0 | — |
| 53 | `manualTurn.requested` | 1 | Hz（**STEP 频率差分，不是标定偏航率**） | STATE；转向前提 |
| 54 | `positionHoldSuspended` | 1 | 0/1 | — |
| 55 | `needsZero` 位图 | 1 | bit0=前向 / bit1=转向 | STATE 可选 |
| 56 | `manualForward.receivedMs 差值` | 1 | ms（距上次前向命令） | 可作为链路活性旁证 |
| 57 | 常量 5 | — | `manualControlMode=5`（固定 ±2° 平滑保持） | — |
| 58 | `targetVehiclePosition` | ×100 | 0.01 count | — |
| 59 | `positionJog.active` | 1 | 0/1 | — |
| 60 | `positionJog.sequence` | 1 | 序号（u32） | — |
| 61 | `positionJog.reason` | 1 | 0 NONE / 1 RUNNING / 2 ARRIVED / 3 STOP / 4 LINK_LOST / 5 SOURCE_CHANGED / 6 FAULT / 7 TIMEOUT | STATE 可选（故障语义） |
| 62 | 编码器来源（信任门后） | 1 | 0=双路 1=仅 enc1 2=仅 enc2 **3=都不可信** | STATE[13]；ODOM 协方差分级依据 |
| 63 | `positionJog.speed` | ×1000 | 0.001 count/50ms（**当前实现恒 0**） | — |
| 64 | `positionJog.goal` | ×100 | 0.01 count | — |
| 65 | `positionJog.referenceSpeed` | ×1000 | 0.001 count/50ms | — |
| 66 | `positionLean.requested` | ×1000 | 0.001° | — |
| 67 | `positionLean.applied` | ×1000 | 0.001° | — |
| 68 | `positionJog.arrival.error` | ×100 | 0.01 count | — |
| 69 | `positionJog.arrival.goodWindows` | 1 | 个 | — |
| 70 | `positionLean.kp` | ×1e6 | 1e-6 deg/count | — |
| 71 | `positionLean.limit` | ×1000 | 0.001° | — |
| 72 | `manualForward.rate` | ×1000 | 0.001°/s | — |
| 73 | `manualForward.phase` | 1 | 0 IDLE / 1 MOVE / 2 BRAKE | — |
| 74 | `manualForward.normalAuthority` | ×1000 | 0.001（0~1 回归权重） | — |

> 列 10/11/19/21/22/52/57/63 是**恒值列**（历史删除/常量），解析时必须照样占位，**不能跳列**。

### 4.3 G 帧（4 Hz，8 个数值字段）逐列映射

| 列 | 源码字段 | 原始缩放 | 单位 / 换算 | ROS 去向 |
| ---: | --- | --- | --- | --- |
| 1 | `millis` | 1 | ms | 时间戳 |
| 2 | `vehiclePosition` | ×100 | `mm = 原始/1080`；**正=后退** | ODOM pose.x（取反） |
| 3 | `vehicleSpeed` | ×1000 | `mm/s = 原始/1000×1.852` | ODOM twist.vx；STATE[4] |
| 4 | `pitch` | ×100 | 0.01° | IMU orientation |
| 5 | `targetBalanceAngle` | ×100 | 0.01° | STATE[3] |
| 6 | `finalBalanceOutput` | 1 | Hz；×0.0625 = mm/s（指令期望速度） | STATE[8] |
| 7 | `manualForward.requested` | ×1000 | 单位存疑（同 D 列 50） | STATE[19] |
| 8 | `btRxBytes` | 1 | B（累计收字节） | STATE[15]；链路活性 |

G 帧**没有**编码器分计数、没有外环权限、没有编码器信任位——所以 **R1 的 `/odom` 若要差速积分，必须用 D 帧的列 25/26**（1 Hz 太粗），或者升级到 §6 的二进制帧。这是 §7 速率缺口的核心论点之一。

### 4.4 量化与解析坑

| 坑 | 说明 | 处理 |
| --- | --- | --- |
| 向零截断 | 固件 `(int)` 强转，负值 -0.5 → 0 | 解析端不要假设四舍五入 |
| 时间戳 | `millis` 是 u32，约 49.7 天回绕；且设备上电=0 | 节点侧用“回绕补偿”换算到 ROS 时间；同时记录主机接收时间用于诊断 |
| 帧丢失 | 行缓冲整行丢弃（D 帧 >895 B 时）；无帧序号 | 用 `millis` 跳变检测丢帧 |
| 行粘连 | 回显与遥测共用 TX 队列，`prepareCommandResponse()` 是空函数 | **先按行切分、再按首字符分流**；出现非 `D`/`G`/已知回显前缀的行 → 记 diag 丢弃 |
| 编码器信任 | 列 62=3 时位置/速度按“都不可信”处理（历史有二号编码器整段无脉冲） | ODOM 协方差放大或停发；详见 §9.3 |

### 4.5 与既有 `software/ros/` 骨架的三处已知不一致（R1 实现前必须统一）

| # | 位置 | 现状 | 规格要求 |
| --- | --- | --- | --- |
| 1 | `software/ros/gframe.py:67` | `speed_mm_s = vals[2]/1000.0`（把 `×1000` 原始值直接当 mm/s） | 应为 `vals[2]/1000.0*1.852`（1 count/50ms = 1.852 mm/s）【可证：`telemetry.cpp:15`】 |
| 2 | `software/ros/README.md:41-42` | 写“`speed/1000 = mm/s`”“1 Hz = 0.0625 mm/s” | 前者与固件文档矛盾；后者是 `finalBalanceOutput` 的 Hz→mm/s 换算，**不是** `vehicleSpeed` 的换算，两个量别混 |
| 3 | `software/ros/gframe.py:26` 白名单 | 允许 `O / ^ / TF / TB / EG / Z / L / D / P / X` 等 | v0 的 ROS 节点只允许 `SP`、`MS`、`?`、`!`（§3.2） |

> 结论：R1 可以直接复用 `UartBackend`（termios，已支持 9600/115200）与 `parse_gframe` 的**解析骨架**，但**换算与白名单必须按本文重写**，并在 R1 验收里加一条“速度换算单测”。

---

## 5. 车 ↔ Jetson 链路：BLE 与有线串口对比（**结论：有线**）

### 5.1 事实与约束

| 事实 | 影响 | 依据 |
| --- | --- | --- |
| **Jetson Nano 原版无板载蓝牙/Wi-Fi**（需 M.2 Key-E 模块才有） | 用 BLE 必须外接 USB 蓝牙适配器 | 【待确认】现场 `lsusb` / `rfkill list` |
| 现固件遥测/命令都走 **USART3（PB10=TX / PB11=RX），9600 8N1**，被 JDY-23 占用 | 有线方案二选一：**新开一路 USART** 或 **拔掉 JDY-23 复用 USART3** | `core/cfg.h:61-70,92-94`【可证】 |
| STM32 侧是 **3.3 V TTL**；Jetson 40-pin 也是 3.3 V TTL；Jetson **不耐 5 V** | 可直连，但 TX/RX 必须交叉、必须共地、**不接 VCC** | `20261113-ROS-PLAN-JETSON.md §0,§4`【可证/历史】 |
| 9600 8N1 理论 960 B/s，固件 TX 预算 800 B/s | 4 Hz/1 Hz 的 D/G 已吃掉约 2/3 带宽；20 Hz 紧凑帧在 9600 上**几乎放不下** | `telemetry.cpp:63-85,119-147`、`cfg.h:92-94`【可证】 |
| BLE 模块数据侧仍是 9600 | BLE 不改变带宽上限，只增加连接间隔/断连风险 | 同上 |

### 5.2 方案 A：BLE（USB 蓝牙适配器 + BlueZ + bleak）

**定位：仅调试/后备，不用于 R2 及以后的连续控制。**

| 项 | 内容 |
| --- | --- |
| 硬件 | Jetson USB-A 口插 BLE 4.0+ 适配器（CSR8510 A10 / RTL8761 等，**具体型号未验证**） |
| 软件栈 | Linux BlueZ（D-Bus）→ `bleak`（纯 Python，依赖 `dbus-fast`）→ 串口语义封装成后端 |
| 固件改动 | **0**（沿用 JDY-23） |
| 服务/特征 | JDY-23 透传：service `0000ffe0-…`，characteristic **`0000ffe1-0000-1000-8000-00805f9b34fb`**（写 + notify）；仓库现有脚本直接用 FFE1【可证：`software/analysis/ble_air_test.py:26,62,65`】 |
| 写方式 | 现有脚本用 `response=True`（带应答写），一行一条命令 |
| 延迟 | 连接间隔（15–50 ms）+ 9600 排队 + 服务端处理；命令往返典型 **20–100 ms**【未验证】 |
| 稳定吞吐 | 受 9600 限制，长期 ≈ **4 Hz G 帧 + 1 Hz D 帧**（现状）；提高到 20 Hz 会挤占命令通道（历史实测 10 Hz G 帧已让 `O` 命令延迟到 0.7–0.9 s）【可证：`cfg.h:379-382` 注释】 |

**必须实现的连接状态机（【未验证】，按经验设计）**：

```text
IDLE → SCAN(按名称/MAC 过滤) → CONNECT → DISCOVER(FFE0/FFE1) → SUBSCRIBE(notify)
     → RUN(收行/发命令) ──断连/超时──→ BACKOFF(1s,2s,5s,10s…) → SCAN
RUN 中：>2 s 无通知 = 链路异常 → 主动 disconnect 重连；重连成功后先发 `SP 0`
```

**风险**：

1. 适配器在 ARM64 + JetPack 4.6（内核 4.9）上的驱动兼容性【未验证】。
2. BlueZ 版本（18.04 默认 5.48）与 bleak 的 D-Bus API 兼容性【未验证】。
3. 权限：需要 `bluetooth` 组 / D-Bus policy，否则 `bleak` 报 `AccessDenied`【未验证】。
4. **断连 ≠ 停车**：固件对 `SP` 没有链路超时（见 §5.7 风险 1），BLE 掉线后车会**保持最后一条速度指令**。
5. 2.4 GHz 共存：Nano 若用 2.4G Wi-Fi + BLE，干扰明显【未验证】。

### 5.3 方案 B：有线串口（**推荐**）

#### B1（推荐）：**新增一路 USART 专供 Jetson**，115200 8N1

| 项 | 内容 |
| --- | --- |
| 引脚候选 | **USART6：PC6(TX)/PC7(RX)** 或 **USART1：PA9(TX)/PA10(RX)**；两者在当前固件引脚表里均未占用（`cfg.h` 全部引脚：PA0/PA1、PA6/PA7、PA8/PB0、PB6/PB7、PB8/PB9、PB10/PB11、PF7/PF9/PC0/PC2）【可证：`cfg.h:16-70`】；**是否已引到车体排针/端子需看原理图**，【未验证】 |
| 波特率 | **115200 8N1**（10 bit/B ⇒ 11520 B/s）；比 9600 高 12 倍，才撑得住 20–50 Hz 紧凑帧 |
| 固件改动 | 有（见 §5.6），是本文最大的实施项 |
| 接线 | 车 TX(3.3V) → Jetson RX；车 RX ← Jetson TX；**GND 共地**；**不接 VCC** |
| 与 BLE 关系 | JDY-23 保持原状，BLE 面板/调参脚本继续可用 |
| 延迟 | 串口本身 <1 ms 传输；pyserial/termios 读轮询 1–5 ms；端到端命令延迟 ≈ 5–20 ms【未验证】 |

#### B2（过渡，零固件改动）：**拔掉 JDY-23，复用 USART3**

- 整块拔掉 JDY-23（不要只断信号线；两个 TX 会抢 PB11）。
- PB10/PB11 → Jetson（40-pin UART `/dev/ttyTHS1` 或 USB-TTL `/dev/ttyUSB0`）。
- 代价：**BLE 通道彻底失效**（面板、`software/analysis/ble_*.py` 全部不可用），且仍限 9600 → 只能跑 R1（4 Hz/1 Hz）。
- 适合：**R1 只读节点 + 离线开发**；R2 起建议切 B1。

#### B3：USB-TTL 适配器接 Jetson USB-A

- 适配器必须是 **3.3 V 电平**（CH340/CP2102 模块常见 3.3V/5V 跳线，**必须选 3.3V**；接 5V 可能损坏 STM32 RX）。
- 设备名 `/dev/ttyUSB0`（CH340/CP210x）或 `/dev/ttyACM0`（部分 CDC）；**不要写死**，用 udev 固定（§5.5）。
- 优点：热插拔方便、可换线；缺点：多一个故障点，且 Jetson Nano 的 USB 供电能力有限【未验证】。

### 5.4 方案对比与推荐

| 维度 | A: BLE | B2: 复用 USART3（有线） | **B1: 新增 USART @115200（推荐）** |
| --- | --- | --- | --- |
| 遥测速率上限 | 4 Hz/1 Hz（现状） | 4 Hz/1 Hz（9600 限制） | **20–50 Hz** |
| 命令延迟 | 20–100 ms【未验证】 | ~5–20 ms | **~5–20 ms** |
| 断连恢复 | 需完整 BLE 状态机 | 无（物理连接） | 无（物理连接） |
| 驱动/配对风险 | 高（适配器/BlueZ/权限） | 低 | 低 |
| 固件改动 | 0 | 0 | **有（§5.6，约 8–16 人时）** |
| 保留 BLE 调参 | 是 | **否** | 是 |
| 占用 | 一个 USB 口 + 适配器 | 车端排针 | 一路 USART + 车端排针 |
| 适合阶段 | 仅调试 | R1 | **R1–R4** |

**推荐**：

1. **R1 用 B2 起步**（零固件改动、先验证节点与协议解析）。
2. **R2 前切到 B1**（115200 新 USART）：这是唯一能同时满足“保留 BLE 调试 + 20–50 Hz 遥测”的路径。
3. BLE（A）只保留为“车上临时看数据”的旁路，不参与控制。

### 5.5 Jetson 侧串口配置（B1/B2/B3 通用）

```bash
# 1) 权限：dialout 组（重新登录生效）
sudo usermod -aG dialout $USER
id | tr ',' '\n' | grep dialout

# 2) udev：按 USB VID/PID 固定设备名（先 lsusb 查实际值；下面是 CH340 的示例，未验证）
echo 'SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="7523", SYMLINK+="balancecar", MODE="0660", GROUP="dialout"' \
  | sudo tee /etc/udev/rules.d/99-balancecar.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/balancecar            # 期望：crw-rw---- root dialout

# 3) 手工确认参数（节点内部会再设一次 termios）
stty -F /dev/balancecar 115200 cs8 -cstopb -parenb raw -echo
stty -F /dev/balancecar -a | head -3

# 4) 回环自检（先短接适配器 TX-RX，不接车）
python3 - <<'PY'
import os, termios, time
fd = os.open("/dev/balancecar", os.O_RDWR | os.O_NOCTTY)
a = termios.tcgetattr(fd)
a[0]=0; a[1]=0; a[2]=termios.CS8|termios.CREAD|termios.CLOCAL; a[3]=0
a[4]=a[5]=termios.B115200
termios.tcsetattr(fd, termios.TCSANOW, a)
os.write(fd, b"PING\n"); time.sleep(0.2)
print("loopback:", os.read(fd, 64))
os.close(fd)
PY
# 期望：loopback: b'PING\n'；测完拔掉短接线，否则接车后收发互串
```

**若用 Jetson 40-pin UART（不经 USB-TTL）**：

| 项 | 内容 |
| --- | --- |
| 引脚 | 40-pin **pin 8 = UART TX**、**pin 10 = UART RX**、pin 6/9/14/… = GND；**pin 1/17 的 3.3V/5V 留空** |
| 设备名 | Orin 系列实测/论坛为 `/dev/ttyTHS1`；**Jetson Nano 原版需现场确认**（`ls -l /dev/ttyTHS*`、`dmesg \| grep ttyTHS`）【未验证】 |
| 使能 | `sudo /opt/nvidia/jetson-io/jetson-io.py` → Configure 40-pin header → pin 8/10 = uarta → reboot |
| 大坑 | 调试 console 可能占用同一 UART：`cat /proc/cmdline \| tr ' ' '\n' \| grep console`，需从 `extlinux.conf` 去掉 `console=…`（**改前先确认 SSH 可用**） |
| 依据 | `docs/validation/analysis/20261113-ROS-PLAN-JETSON.md §2`【历史，未在当前 Nano 上验证】 |

### 5.6 固件侧改动点清单（B1 实施项，**本规格不实施**）

| # | 改动 | 位置（建议） | 要点 | 估时 |
| --- | --- | --- | --- | --- |
| 1 | 新增 UART 初始化 | `core/cfg.h` + `main.cpp setup()` | 选 USART6 或 USART1；115200 8N1；引脚/时钟/中断优先级；编译开关 `LAB_UART_JETSON` | 2 h |
| 2 | 接收环形缓冲 + 行解析复用 | 新文件 `panel/link_uart.*` 或抽 `panel/cmd.cpp` | 单次最多读 32 B、48 B 行缓冲、超长整行丢弃——**语义必须与 BLE 完全一致** | 3 h |
| 3 | 命令回显抽象 | `panel/cmd.cpp` | 现在 `QueuedBtReply` 固定写 `BTSerial` 的 `txPushLine`；需改成“回显目标可切换”（BLE 回显到 USART3，Jetson 命令回显到 USART6） | 3 h |
| 4 | 二进制遥测帧发送器 | 新文件 `panel/telemetry_v1.*` | §6 帧格式；独立 TX 缓冲；**不要复用 800 B/s 预算** | 3 h |
| 5 | **SP 链路超时看护** | `control/cascade.cpp` 或 `main.cpp` | 建议：`SP` 之后 N ms（如 500 ms）无新 `SP` → `speedCmd=0`；**这是 R2 的硬前置**（见 §5.7） | 2 h |
| 6 | 遥测分频独立 | `main.cpp` | Jetson 链路 20–50 Hz；BLE 链路保持 D 1 Hz / G 4 Hz，互不影响 | 1 h |
| 7 | 回归 + 编译 | `test/` | 行解析/CRC/边界；`pio run` 通过 | 2 h |

合计 **约 8–16 人时**（不含实车联调）；全部【未验证】。

> 备选（更省）：只做 #1/#2/#4/#6，不做 #3（Jetson 命令回显只进 BLE 通道或干脆不回显）——但 `SP ok` 回显是 R2 验收依据，建议保留 #3。

### 5.7 链路风险（按严重度）

1. **【最高】固件对 `SP` 无链路超时**：`speedCmd` 只在 `^` 通路接管、故障、`MS` 收缩时被清（`cascade.cpp:264-267`）；**串口断/节点崩/线被拔 → 车保持最后速度指令继续跑**。ROS 侧看门狗只能覆盖“节点还活着但没收到 cmd_vel”的情况。**必须在固件侧加 SP 超时（§5.6 #5）**，这是 R2 的硬门控。
2. **半双工/共地错误**：不共地会出现随机乱码；TX/RX 不交叉会完全无数据。
3. **电平**：USB-TTL 模块误设 5 V；Jetson 40-pin 误接 5 V/3.3V 电源到车板。
4. **两个 TX 抢线**：B2 忘拔 JDY-23。
5. **B1 引脚不可用**：USART6/USART1 是否已引出到端子，需看原理图/实物。

---

## 6. 协议 v1 定义（文本命令 + 二进制遥测帧）

> 协议 v1 只用于**新的 Jetson 有线 UART**。**USART3(BLE) 的文本协议与 D/G 帧保持不变**（§3 冻结项不受影响）。

### 6.1 设计原则

1. 命令侧：**沿用 v0 文本行协议**（同一套 `handleLine` 语义），保证 `SP/MS/?/!` 行为一致，减少回归面。
2. 遥测侧：新链路上用**二进制定长帧**替代 D/G（D/G 在 BLE 上继续用），理由：20–50 Hz 下文本帧太长、解析慢、无校验。
3. 帧带 **seq + CRC16**，能统计丢帧/误帧；能自动失步恢复。
4. 帧**只增不改**：`ver` 升级 + `len` 允许扩展；未知 `ver` 直接丢弃并计错。

### 6.2 文本命令（v1，115200 链路）

与 §3.2 完全一致（`SP`/`MS`/`?`/`!`/参数），外加**建议新增**（均【未验证】、需固件配合）：

| 命令（建议） | 语义 | 说明 |
| --- | --- | --- |
| `ST` | 急停：`speedCmd=0` + 清速度积分 + 置“需重新使能”标志 | 比 `SP 0` 更彻底；**目前固件没有**，R2 前建议加 |
| `VER` | 回显协议/固件版本与能力位 | 便于节点自动降级 |
| `TR <diffHz>` | 设置差速转向 STEP 频率（0=直行） | 导航栈前置（§10 R4）；**目前只有 `^` 手动通路可转向且带 350 ms 看护** |
| `HB <ms>` | 设置/查询 `SP` 超时看护时间 | 与 §5.6 #5 配套 |

> 在 `ST`/`TR` 未实现前，ROS 侧的急停 = `SP 0`（仅停平移，**保持平衡**，车仍站立）；这不是“切断动力”。

### 6.3 二进制遥测帧 v1（草案）

**帧结构（小端）**：

| offset | 字节 | 字段 | 说明 |
| ---: | ---: | --- | --- |
| 0 | 1 | `0xAA` | 帧头 1 |
| 1 | 1 | `0x55` | 帧头 2 |
| 2 | 1 | `ver` | 协议版本 = `0x01` |
| 3 | 1 | `len` | payload 字节数 = **28**（上限 64，留扩展） |
| 4 | 1 | `seq` | 帧序号，u8 回绕；用于统计丢帧 |
| 5 | 28 | `payload` | 见下表 |
| 33 | 2 | `crc16` | CRC16-CCITT-FALSE，覆盖 `ver,len,seq,payload`（offset 2..32） |

帧总长 = **35 B**。

**payload 字段表**：

| 偏移 | 类型 | 字段 | 缩放 | 范围/精度 | 来源（D 帧列） |
| ---: | --- | --- | --- | --- | --- |
| 0 | u32 | `ms` | 1 | ms，49.7 天回绕 | 列 1 |
| 4 | i32 | `enc1` | 1 | 编码器 1 累计 count | 列 25 |
| 8 | i32 | `enc2` | 1 | 编码器 2 累计 count | 列 26 |
| 12 | i32 | `pos` | 0.01 count | ±21,474,836 count（≈1988 m） | 列 23 |
| 16 | i16 | `speed` | **0.01 count/50ms** | ±327 count/50ms；=0.0185 mm/s/LSB | 列 17 |
| 18 | i16 | `pitch` | 0.01° | ±327.67° | 列 2 |
| 20 | i16 | `pitch_rate` | 0.01°/s | ±327.67°/s | 列 3 |
| 22 | i16 | `target` | 0.01° | ±327.67° | 列 4 |
| 24 | i16 | `hz` | 1 Hz | ±32767 Hz | 列 15 |
| 26 | u16 | `flags` | 位图 | 见下 | 列 41/62/44 等 |

**flags 位定义（草案）**：

| 位 | 含义 |
| ---: | --- |
| 0 | `fallen`：倒地保护当前生效（`fallStopCount` 增加后置 1，需 `ST`/重启清） |
| 1–2 | `encoder_trust`：0 双路 / 1 仅 enc1 / 2 仅 enc2 / 3 都不可信（D 列 62） |
| 3 | `manual_active`：`^` 手动通路占用中（此时 `SP` 会被清） |
| 4 | `outer_authority_low`：`outerLoopAuthority < 0.2`（大角度，外环权限衰减） |
| 5 | `speed_saturated`：`\|speedError\| > 8`（速度环角修正饱和） |
| 6–15 | 保留（必须置 0，接收端忽略） |

**参考编解码（可直接给实现代理当单测基线）**：

```python
import struct

FLAGS_LAYOUT = "<IiiihhhhhH"   # ms, enc1, enc2, pos, speed, pitch, pitch_rate, target, hz, flags
FRAME_VER = 0x01

def crc16_ccitt_false(data: bytes, crc: int = 0xFFFF) -> int:
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if (crc & 0x8000) else (crc << 1) & 0xFFFF
    return crc

def build_frame(seq: int, ms: int, enc1: int, enc2: int, pos_c100: int,
                speed_c100_50ms: int, pitch_c100: int, pitch_rate_c100: int,
                target_c100: int, hz: int, flags: int) -> bytes:
    payload = struct.pack(FLAGS_LAYOUT, ms, enc1, enc2, pos_c100,
                          speed_c100_50ms, pitch_c100, pitch_rate_c100,
                          target_c100, hz, flags)
    head = bytes([FRAME_VER, len(payload), seq & 0xFF])
    body = head + payload
    return b"\xAA\x55" + body + struct.pack("<H", crc16_ccitt_false(body))

class V1Parser:
    """字节流 → 帧；失步后丢弃到下一个 0xAA55。"""
    def __init__(self):
        self.buf = bytearray()
        self.bad_crc = 0
        self.bad_ver = 0
        self.last_seq = None
        self.lost = 0

    def feed(self, data: bytes):
        self.buf += data
        out = []
        while True:
            i = self.buf.find(b"\xAA\x55")
            if i < 0:
                self.buf.clear(); break
            if i > 0:
                del self.buf[:i]
            if len(self.buf) < 5:
                break
            ver, ln, seq = self.buf[2], self.buf[3], self.buf[4]
            if ver != FRAME_VER or not (28 <= ln <= 64):
                self.bad_ver += 1
                del self.buf[:2]          # 丢弃一个字节，继续找下一个帧头
                continue
            total = 5 + ln + 2
            if len(self.buf) < total:
                break
            body = bytes(self.buf[2:5 + ln])
            crc = struct.unpack_from("<H", self.buf, 5 + ln)[0]
            if crc16_ccitt_false(body) != crc:
                self.bad_crc += 1
                del self.buf[:2]
                continue
            fields = struct.unpack_from(FLAGS_LAYOUT, self.buf, 5)
            if self.last_seq is not None:
                self.lost += (seq - self.last_seq - 1) & 0xFF
            self.last_seq = seq
            out.append(fields)
            del self.buf[:total]
        return out
```

### 6.4 带宽账（115200 与 9600）

**线速**：8N1 = 10 bit/byte ⇒ 115200 → **11520 B/s**；9600 → **960 B/s**。

| 链路 | 帧率 | 帧长 | 遥测占用 | 占线速 | 余量（命令/回显） |
| --- | ---: | ---: | ---: | ---: | ---: |
| **115200** | 20 Hz | 35 B | **700 B/s** | 6.1% | 充裕 |
| **115200** | 50 Hz | 35 B | **1750 B/s** | 15.2% | 充裕（可再加 IMU 高频帧） |
| 115200 | 50 Hz + D 0.2 Hz | 35 B + ~410 B | ≈1832 B/s | 15.9% | 充裕 |
| 9600 | 20 Hz | 35 B | **700 B/s** | 72.9% | **几乎无**（回显会顶掉帧） |
| 9600 | 50 Hz | 35 B | 1750 B/s | **182%** | ❌ 不可能 |
| 9600 | 4 Hz G + 1 Hz D（现状） | ~55 B + ~410 B | ≈630 B/s | 65.6% | 160–200 B/s（现状 `O` 延迟的根因） |

> **帧长口径（别当实测值）**：表里 D≈410 B、G≈55 B 是**按字段宽度/当前数值量级估算**，没有抓包核对【未验证】。固件注释记录 D 帧“最长约 900 B”、行缓冲 896 B（`telemetry.cpp:64-65,171-172,254`）；G 帧“当前字段最长约 70 字符”（`telemetry.cpp:326`）。实际字节数应以 `wc -c` 抓一帧为准，接入前把真实值代回本表重算一次。

**结论**：

- **115200 下 20 Hz 默认、50 Hz 上限都轻松**；这正是不推荐 9600 的原因。
- **9600 上 20 Hz 只在“停止 D/G、只发二进制帧”时勉强成立**（且要给回显让出至少 100 B/s）；50 Hz 不可能。
- 固件现有 TX 预算是硬编码 800 B/s（`txBudgetBytes += dt_us*0.0008f`，上限 40 B/次）【可证：`telemetry.cpp:75-85,127-147`】——**新 USART 不能复用该预算**，否则 20 Hz 也会被限速。

### 6.5 与 D/G 帧的共存/替换策略

| 链路 | 遥测内容 | 理由 |
| --- | --- | --- |
| USART3（BLE，JDY-23） | **保持 D 1 Hz + G 4 Hz 不变** | 面板/CSV/历史脚本兼容；带宽已满 |
| 新 USART（Jetson） | **只发 v1 二进制帧 20–50 Hz**；D 帧降为 0.2 Hz（5 s 一帧）仅用于人工对照 | 避免两条链路重复大帧；D 帧用于“字段级对表”诊断 |
| 命令 | 两链路都可发，但**同一时刻只允许一个控制源** | 避免 BLE 面板与 ROS 抢 `SP`；建议 v1 加“控制权”互斥（未实现） |

---

## 7. 速率缺口分析（为什么 4 Hz / 1 Hz 不够）

### 7.1 现状

| 帧 | 频率 | 周期 | 可用字段 | 主要缺陷 |
| --- | ---: | ---: | --- | --- |
| G | 4 Hz | 250 ms | pos/speed/pitch/target/hz/manual/btRx | 无编码器分计数、无信任位、无权限 |
| D | 1 Hz | 1000 ms | 全 74 列 | 太慢，只能做“慢诊断” |

### 7.2 缺口量化

| 用途 | 需要 | 4 Hz/1 Hz 的问题 |
| --- | --- | --- |
| `/odom` 位姿积分 | 20–50 Hz | 250 ms 一采样：15 mm/s 下每帧跳 3.75 mm，`rostopic echo` 呈阶梯；`/tf` 在 rviz 里明显一顿一顿 |
| `/imu`（姿态） | ≥20 Hz（robot_localization/2D EKF 常规） | 4 Hz 使姿态估计滞后 125 ms 均值；ROS1 导航栈（`move_base`）局部代价地图需要 ≥10 Hz 的 tf |
| ROS 侧速度闭环（R3） | ≥20 Hz | 4 Hz 采样 + 250 ms 延迟，闭环带宽 <1 Hz，无法抑制车体 1 Hz 摆动（`cfg.h:133` 记录 G 帧主周期 ≈1.00 s） |
| 看门狗/急停 | 命令侧 ≤50 ms 周期 | 9600 文本帧吃掉带宽，命令延迟已被实测到 0.7–0.9 s（10 Hz G 帧时代）【可证：`cfg.h:381`】 |
| 丢帧检测 | 帧序号/CRC | 文本帧无 seq/CRC，只能靠 `millis` 跳变猜 |

### 7.3 速率需求表（节点侧目标）

| 话题 | R1（只读，v0 链路） | R2–R3（v1 链路） | 依据 |
| --- | ---: | ---: | --- |
| `/imu` | 4 Hz（能跑即算过） | **20 Hz 默认 / 50 Hz 上限** | 姿态/角速度 |
| `/odom` | 4 Hz | **20 Hz 默认 / 50 Hz 上限** | 轮速积分 |
| `/tf` (odom→base_link) | 4 Hz | **20 Hz** | 导航栈局部代价地图 ≥10 Hz |
| `/balance_car/state` | 1 Hz（D 帧） | **10 Hz**（从 20 Hz 帧抽稀） | 诊断/面板 |
| `/cmd_vel` 订阅 | 不订阅 | **≤20 Hz**（节点不限，固件命令通道限） | 行协议 48 B/行 |
| 控制侧看护 | — | 500 ms 无消息 → `SP 0`（§8.3） | 安全 |

### 7.4 建议

1. **默认 20 Hz**：115200 下只占 6% 带宽，odom/tf 足够顺滑；50 Hz 作为“调导航栈时再开”的选项。
2. **不要试图在 9600 上做 20 Hz**（除非砍掉 D/G，见 §6.4）。
3. 二进制帧里已带 `seq`，R1 验收必须能报出“丢帧率 = 0”或给出丢帧率数字。

---

## 8. 桥接节点架构（`rospy`，Jetson 侧 / ROS 1 Melodic）

### 8.1 进程模型（v0：单进程单节点）

```text
┌────────────────────────────── Jetson Nano (ROS 1 Melodic, 本机 roscore) ──────────────────────────────┐
│  balance_bridge (rospy, 单节点, 独占串口)                                                │
│                                                                                        │
│  SerialLink ── 线程/定时器读 → LineBuffer/FrameParser ──┬─→ /imu     (sensor_msgs/Imu)  │
│   (pyserial/termios, 115200)                                  ├─→ /odom    (nav_msgs/Odometry)│
│                                                         ├─→ /tf      (odom→base_link)   │
│                                                         └─→ /balance_car/state          │
│                                                                                        │
│  /cmd_vel ──→ 限幅/斜率限制 ──→ 看门狗 ──→ "SP <v>\n" ──→ 串口写                        │
│  /balance_car/estop (std_srvs/Trigger) ──→ 锁存 + "SP 0"                               │
└────────────────────────────────────────────────────────────────────────────────────────┘
```

**为什么单进程**：① 一个串口不能被两个进程同时打开（既有教训：`software/ros/README.md` 已知约束）；② 命令/遥测共享同一物理链路，拆进程只会增加状态同步成本。**launch 里只起一个节点**（v0 选单节点）。

**启动顺序（ROS 1 必须有 master）**：`roscore`（Jetson 本机）→ 节点；`ROS_MASTER_URI` 默认 `http://localhost:11311`，单机无需配置。用 `roslaunch` 时若没有 master，launch 会自动拉起。

### 8.2 节点状态机

```text
BOOT
 └─(open serial, 失败重试 1s)→ LINK_WAIT
      └─(≥1 个有效帧, 超时 5s)→ SELF_CHECK
           ├─ 发 "SP 0" 并期望回显 "SP ok 0.000"         ← 失败→LINK_WAIT
           ├─ (R2+ 且固件支持) 发 "?" 解析 PAR，读 MS/SP  ⇒ 记录基线
           └─ (可选) 发 "!" 检查 signChain2 ⇒ OK          ← 不 OK → 只允许 R1（G1 未过）
                └─→ READY（只发布）
                     └─(首个 /cmd_vel)→ ACTIVE
ACTIVE/READY ──(estop 服务)→ ESTOP_LATCHED（持续发 SP 0，直到 reset 服务）
任意状态 ──(串口异常/连续 CRC 错/超时)→ LINK_LOST（发 SP 0 尽力而为，停发消息，重连）
```

### 8.3 安全策略（R2 起强制）

| 机制 | 规格 | 说明 |
| --- | --- | --- |
| **限幅** | `SP = clamp(-539.96 × linear.x, -SP_MAX, +SP_MAX)`；默认 `SP_MAX = 8`（=0.0148 m/s），参数可配但**不得超过 MS 与 8 的较小值** | 8 是速度环饱和临界点（§3.3） |
| **斜率限制** | `\|ΔSP\|/Δt ≤ 20 (count/50ms)/s`（≈37 mm/s²） | 防止阶跃让车"点头"；【未验证】初值 |
| **看门狗** | 500 ms 无 `/cmd_vel` → **`SP 0`**（只发一次 + 边沿日志） | 覆盖“上层节点崩了但本节点还活” |
| **急停服务** | `/balance_car/estop`（`std_srvs/Trigger`）：锁存 + `SP 0`；返回 `success=true, message="estopped, sp_was=…"` | `SP 0` 只停平移，**车仍保持平衡**（不是断动力） |
| **复位** | `/balance_car/clear_estop`（`std_srvs/Trigger`）：清锁存 | 清锁存后不自动恢复速度，等下一条 `/cmd_vel` |
| **启动** | 打开串口后**先发 `SP 0`**，再开始发布 | 防止上电继承旧 `SP`（固件 `SP` 断电不保存，但热重启/重连会留） |
| **退出** | SIGINT/SIGTERM → 发 `SP 0` → 关串口 | 不留“最后速度” |
| **命令白名单** | 只允许 `SP`、`MS`、`?`、`!`（§3.2） | 任何其它命令在代码层断言拒绝 |
| **链路丢失** | 连续 3 帧 CRC 错 或 1 s 无帧 → `LINK_LOST` | 重连成功后从 SELF_CHECK 走一遍（含 `SP 0`） |
| **禁止** | 不在代码里做 `SAVE/LOAD/DEF`、不改平衡参数 | §3.5 |

> ⚠️ **看门狗的盲区**：上述看门狗只能覆盖“ROS 节点活着、上层不发”。若**串口线被拔/STM32 复位/节点被杀**，固件侧没有 `SP` 超时（§5.7 风险 1），车会保持最后速度。**R2 门控要求固件先加 SP 超时（§5.6 #5）**，或在验收里明确接受“拔线=保持速度”的风险（不推荐）。

### 8.4 话题 / 服务 / 参数总表

| 名称 | 方向 | 类型 | 队列/传输 | 目标频率 | 说明 |
| --- | --- | --- | --- | ---: | --- |
| `/imu` | pub | `sensor_msgs/Imu` | `queue_size=5` + `tcp_nodelay=True` | 4 Hz（v0）/ 20 Hz（v1） | 只有 pitch/角速度 y 有效 |
| `/odom` | pub | `nav_msgs/Odometry` | `queue_size=10` | 4 Hz / 20 Hz | 编码器轮式里程 |
| `/tf` | pub | `tf/tfMessage`（`tf.TransformBroadcaster`） | `queue_size=100` | 4 Hz / 20 Hz | 仅 `odom→base_link` |
| `/balance_car/state` | pub | `std_msgs/Float32MultiArray` | `queue_size=10` | 1 Hz（v0）/ 10 Hz（v1） | 布局见 §8.6 |
| `/balance_car/diag` | pub（可选） | `std_msgs/String`（JSON） | `queue_size=5` | 1 Hz | 链路统计/错误/解析异常，便于 `rostopic echo` 排障 |
| `/cmd_vel` | sub | `geometry_msgs/Twist` | `queue_size=10` + `tcp_nodelay=True` | 不限制（建议 ≤20 Hz） | `linear.x` 有效；`angular.z` v0 不支持（§8.8） |
| `/balance_car/estop` | srv | `std_srvs/Trigger` | 默认 | 事件 | 锁存急停 |
| `/balance_car/clear_estop` | srv | `std_srvs/Trigger` | 默认 | 事件 | 清锁存 |

> **ROS 1 没有 QoS**：`queue_size` 是**发布端本地队列**，不是端到端可靠性；跨机时 ROS 1 自动在 TCP/UDP 间选，`tcp_nodelay=True` 只对 TCP 生效（关 Nagle，避免小消息被攒包）。中文社区常说的“QoS 问题”在 ROS 1 对应的是**队列长度 + TCP/UDP 选择 + 网络带宽**。

**参数（ROS 1 参数服务器；`rosparam` / launch `<param>` / 命令行 `_name:=value`）**：

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `~device` | `/dev/balancecar` | B1 用 udev 固定名；B2 用 `/dev/ttyTHS1`；【待确认】现场 |
| `~baud` | `115200` | B2 过渡期改 `9600` |
| `~protocol` | `v1_binary` | `v0_text`（D/G 文本）/ `v1_binary` |
| `~frame_id_odom` | `odom` | |
| `~frame_id_base` | `base_link` | |
| `~frame_id_imu` | `imu_link` | |
| `~imu_pitch_sign` | `+1` | 【未验证】标定后可能 -1 |
| `~counts_per_meter` | `10800.0` | 10.8 count/mm |
| `~wheel_separation` | `0.20` | 【未验证】实测轮距 |
| `~left_encoder` | `2` | 1/2 哪个是左轮【未验证】（motor2 = 共模 − 差模） |
| `~cmd_vel_max_mps` | `0.015` | 默认对应 SP=8.1 |
| `~sp_max` | `8.0` | 硬上限 |
| `~cmd_vel_timeout_s` | `0.5` | 看门狗 |
| `~publish_state_hz` | `10.0` | 状态抽稀 |
| `~replay` | `""` | 非空则进入离线回放模式（读文本/二进制文件，不开串口） |

### 8.5 传输与队列策略（ROS 1 无 QoS）

| 话题 | 队列 / 传输 | 理由 |
| --- | --- | --- |
| `/imu` | `queue_size=5`、`tcp_nodelay=True` | 传感器流可丢；Nagle 会给小消息引入 10–40 ms 抖动，20–50 Hz 下必须关 |
| `/cmd_vel` | `queue_size=10`、`tcp_nodelay=True` | 控制指令；队列小，避免积压旧速度导致“延迟执行” |
| `/odom`、`/tf` | `queue_size=10` / `/tf` 用 `queue_size=100` | 导航栈/`robot_localization` 订阅方按默认队列；数据量小 |
| `/balance_car/state` | `queue_size=10` | 诊断用，量小 |

> ROS 1 的“可靠性”由传输层决定（本地回环默认 TCP；跨机可被 `~tcp_nodelay`/`/use_sim_time` 等影响）。**不存在 ROS 2 那种 best-effort QoS**；如果遇到“高频消息延迟”，先查 `queue_size` 与 Nagle，而不是找 QoS 配置。

### 8.6 `/balance_car/state` 布局（`std_msgs/Float32MultiArray`，v0）

> 为什么不用自定义 msg：**不想让 R1 依赖 catkin 构建**——装 `ros-melodic-ros-base` 后 `python3` 脚本直接能跑；自定义 msg 需要建 catkin 包 + `message_generation` + `catkin_make`（既有骨架 `software/ros/README.md:14-17` 已踩过“不能假设有构建环境”的坑）。`Float32MultiArray` 零构建即可用；等 R3 字段稳定、并决定建 catkin 包后，再上自定义 msg（§8.8）。

**索引表（`data` 长度 = 25）**：

| 索引 | 字段 | 单位 | 来源（D 帧列） |
| ---: | --- | --- | --- |
| 0 | `t_sec` | s | 列 1 / 1000 |
| 1 | `pitch_deg` | ° | 列 2 /100 |
| 2 | `pitch_rate_dps` | °/s | 列 3 /100 |
| 3 | `target_deg` | ° | 列 4 /100 |
| 4 | `speed_mm_s` | mm/s | 列 17 /1000×1.852 |
| 5 | `raw_speed_mm_s` | mm/s | 列 18 /1000×1.852 |
| 6 | `pos_mm` | mm | 列 23 /1080（**正=后退**，保持固件符号） |
| 7 | `pos_err_mm` | mm | 列 24 /1080 |
| 8 | `final_hz` | Hz | 列 15 |
| 9 | `turn_hz` | Hz | 列 16 |
| 10 | `outer_authority` | 0~1 | 列 9 /1000 |
| 11 | `enc1_count` | count | 列 25 |
| 12 | `enc2_count` | count | 列 26 |
| 13 | `encoder_trust` | 0/1/2/3 | 列 62 |
| 14 | `speed_src_mode` | 0/1/2 | 列 41 |
| 15 | `bt_rx_bytes` | B | G 帧列 8（D 帧无此列） |
| 16 | `fall_stop_count` | 次 | 列 44 |
| 17 | `motor1_hz` | Hz | 列 27 |
| 18 | `motor2_hz` | Hz | 列 28 |
| 19 | `manual_req_mdeg` | 0.001°（**单位存疑**） | 列 50 |
| 20 | `manual_applied_mdeg` | 0.001°（同上） | 列 51 |
| 21 | `manual_phase` | 0/1/2 | 列 73 |
| 22 | `manual_ms_since_cmd` | ms | 列 56 |
| 23 | `kalman_bias_dps` | °/s | 列 30 /1000 |
| 24 | `acc_pitch_deg` | ° | 列 29 /100 |

> ⚠️ **float32 精度**：`t_sec` 用 float32 装 `ms/1000`，超过约 4.6 h 后 1 ms 分辨率不够；**消息时间一律以 header.stamp 为准**，`t_sec` 只做排序/显示。
> 【未验证】列 50/51 的单位（`0.001°` vs 旧文档“档位×1000”）在 R1 阶段就要对一次，对不上就先把 19/20 置 `NaN`。

### 8.7 launch 草案（ROS 1 `.launch` XML；catkin 可选）

```xml
<!-- launch/balance_bringup.launch -->
<launch>
  <arg name="device"   default="/dev/balancecar"/>
  <arg name="baud"     default="115200"/>
  <arg name="protocol" default="v1_binary"/>

  <node pkg="balance_car_bridge" type="balance_bridge.py" name="balance_bridge"
        output="screen" required="true">
    <param name="device"            value="$(arg device)"/>
    <param name="baud"              value="$(arg baud)"/>
    <param name="protocol"          value="$(arg protocol)"/>
    <param name="cmd_vel_max_mps"   value="0.015"/>
    <param name="sp_max"            value="8.0"/>
    <param name="cmd_vel_timeout_s" value="0.5"/>
    <param name="publish_state_hz"  value="10.0"/>
  </node>
</launch>
```

> 不设置开机自启（项目约定）。启动方式二选一，写进 README：
> ① 建了 catkin 包：`source /opt/ros/melodic/setup.bash && roslaunch balance_car_bridge balance_bringup.launch`（会同时拉起 master 与节点）；
> ② **不建包（v0 默认）**：`source /opt/ros/melodic/setup.bash && python3 nodes/balance_bridge.py _device:=/dev/balancecar _baud:=115200`（命令行私有参数用 `_{name}:=value`，或 `rosparam set /balance_bridge/...`）。
> 【待确认】是否做 catkin 包：不做 = 零构建、`rosrun`/`python3` 直接跑；做 = launch/参数管理更规范，但 R1 多 1–2 人时。

### 8.8 已知功能缺口（v0 不做，必须显式声明）

1. **`/cmd_vel.angular.z` 不支持**：`SP` 只能改共模速度；转向只有 `^ <diffHz>,<gear>` 手动通路（据文档带 350 ms 刷新看护、且 T/U=0；**当前代码未逐行核对，未验证**）【文档：`docs/turning.md:18,70,78`】。v0 收到 `angular.z≠0` 时：限频 WARN 一次 + 忽略，并在 `state` 里不可见（无字段）。
2. **无自定义 msg**（§8.6）。
3. **无 EKF**（§9.5）。
4. **无硬件急停确认**：`SP 0` 不切断动力；真正的“断电急停”需硬件（继电器/电池开关），【待确认】是否要加。

### 8.9 **R1 只读节点接口清单（实现代理的验收依据）**

> R1 定义：**只发布、不订阅、不发任何命令**（除启动时为安全发一条 `SP 0`；若实现代理连这条都想省，必须写成参数 `send_safe_stop_on_start` 默认 `true`）。

| # | 话题 | 类型 | 队列/传输 | 频率（R1 门槛） | 字段来源 | 退化/异常行为 |
| ---: | --- | --- | --- | --- | --- | --- |
| 1 | `/imu` | `sensor_msgs/Imu` | `queue_size=5`、`tcp_nodelay=True` | **≥3.5 Hz**（v0 链路应约 4 Hz） | G 列 4；D 列 2/3 可用时优先 | 无帧 >1 s → 不发布（不要发旧值）；`frame_id=imu_link` |
| 2 | `/odom` | `nav_msgs/Odometry` | `queue_size=10` | **≥3.5 Hz** | G 列 2/3（位置/速度）；有 D 帧时用列 25/26 差分 | 列 62=3 → 协方差 ×100 并 WARN |
| 3 | `/tf` | `tf/tfMessage`（`tf.TransformBroadcaster`） | `queue_size=100` | 与 `/odom` 同频 | 由 `/odom` 派生的 `odom→base_link` | 与 `/odom` 同一时刻发布 |
| 4 | `/balance_car/state` | `std_msgs/Float32MultiArray` | `queue_size=10` | **≥0.9 Hz** | D 帧（§8.6 索引表） | D 帧缺失时用 G 帧能填的槽位，其余 `NaN` |
| 5 | `/balance_car/diag` | `std_msgs/String` | `queue_size=5` | 1 Hz | 解析统计（行数/坏行/CRC/帧龄） | 可选但强烈建议（排障用） |

**逐字段验收（R1 必须逐条 `echo` 一次）**：

| 消息 | 必填字段 | 期望 |
| --- | --- | --- |
| `/imu` | `header.stamp`、`header.frame_id`、`orientation`、`angular_velocity`、`angular_velocity_covariance` | `frame_id=imu_link`；四元数模长 ≈1（±1e-3）；`orientation_covariance[0]=0.01`、`[1]=1e-4`、`[2]=0.01`；`linear_acceleration_covariance[0]=-1` |
| `/odom` | `header.stamp`、`frame_id=odom`、`child_frame_id=base_link`、`pose.pose.position.x`、`pose.covariance`、`twist.twist.linear.x`、`twist.covariance` | 静止时 `x` 漂移 <5 mm/min（【未验证】目标值）；`twist.vx` 与 G 列 3 换算一致 |
| `/tf` | `transforms[0].header.frame_id=odom`、`child_frame_id=base_link`、`transform.translation.x`、`rotation` | 与 `/odom.pose` 同值 |
| `/balance_car/state` | `data` 长度 = **25** | 索引 0/1/4/6/13 有非 NaN 值 |

**R1 验收命令（逐条给结果，贴进实施记录）**：

```bash
source /opt/ros/melodic/setup.bash
# ROS_MASTER_URI 默认 http://localhost:11311（单机不需配）

roscore &                                                   # 若未起；或由 roslaunch 自动拉起
rosnode list | grep balance                                 # 期望 /balance_bridge
rostopic list | grep -E 'imu|odom|tf|balance_car'           # 期望 5 个（含 diag）
rostopic hz /imu                                            # 期望 average rate ≈ 4（v0 链路）
rostopic hz /odom
timeout 5 rostopic echo -n1 /imu
timeout 5 rostopic echo -n1 /odom
rosrun tf tf_echo odom base_link                            # 期望持续输出平移/旋转
rosrun tf tf_monitor                                        # 可选：TF 树/延迟
timeout 5 rostopic echo -n1 /balance_car/state              # 期望 data 长度 25
rosnode info /balance_bridge                                # 期望 Subscriptions 为空（R1 只读）
roswtf                                                      # 静态自检；已知 bag/网络类 warning 记录即可
timeout 10 rosbag record -O /tmp/r1.bag /imu /odom /tf /balance_car/state
rosbag info /tmp/r1.bag                                     # 期望 4 个 topic、时长约 10 s
# 回放验证：rosbag play /tmp/r1.bag 后重新执行上面 echo/hz
# 离线回放（不接车）：原始行存 logs/r1_raw.txt
python3 nodes/balance_bridge.py _replay:=logs/r1_raw.txt
```

**R1 “车没被碰”的证明**：运行前后各发一次 `?`，比较 `SP=` 必须都是 `0.000`；D 帧列 16（`turnOutput`）与列 15 不应出现由节点引起的阶跃；实施记录里贴两次 `PAR` 回显。

---

## 9. TF / URDF / 里程计（odom）

### 9.1 坐标系树（REP-105/REP-103）

```text
map ──(AMCL, R4 才有)──→ odom ──(balance_bridge)──→ base_link ──┬── imu_link（fixed，未标定安装角）
                                                                    ├── left_wheel_link  （continuous，绕 y）
                                                                    └── right_wheel_link （continuous，绕 y）
```

- R1 只广播 `odom → base_link`（动态）。
- `base_link → *_link` 由 `robot_state_publisher` + URDF 提供（静态/关节状态）。
- **ROS 1 语境**：Melodic 同时有 `tf`（`tf/tfMessage`、`tf.TransformBroadcaster`）与 `tf2_ros`（`tf2_ros.TransformBroadcaster/TransformListener`）。本规格 v0 **用 `tf` 发布**（依赖少、示例多），`tf2_ros` 可用于订阅/调试（`rosrun tf2_ros tf2_echo`）；两者在 ROS 1 内**可互操作**（`tf2_ros` 桥接 `tf`），不要混发同一条边。
- **命名**：`base_link`、`left_wheel_link`、`right_wheel_link`、`imu_link`；不用 `base_footprint`（2D nav 可选，R4 再加，避免现在多一层）。
- 【未验证】整车几何：轮径、轮距、IMU 安装角、轮距中心是否与 `base_link` 重合。

### 9.2 URDF 草案（xacro 片段，数值全部待实测）

```xml
<?xml version="1.0"?>
<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="balance_car">
  <!-- ===== 待实测参数（当前为推算/占位值，全部【未验证】） ===== -->
  <xacro:property name="wheel_radius"   value="0.0318"/>  <!-- 3200 微步×0.0625mm ⇒ 周长 200mm ⇒ r≈31.8mm -->
  <xacro:property name="wheel_separation" value="0.20"/>  <!-- 左右轮中心距，卷尺实测 -->
  <xacro:property name="wheel_width"    value="0.02"/>
  <xacro:property name="base_height"    value="0.0318"/>  <!-- 车体原点离地 -->

  <link name="base_link"/>
  <link name="imu_link"/>
  <joint name="imu_joint" type="fixed">
    <parent link="base_link"/><child link="imu_link"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>   <!-- BMI270 竖装；安装角【未验证】，标定后改这里 -->
  </joint>

  <link name="left_wheel_link">
    <visual><geometry><cylinder radius="${wheel_radius}" length="${wheel_width}"/></geometry></visual>
    <collision><geometry><cylinder radius="${wheel_radius}" length="${wheel_width}"/></geometry></collision>
    <inertial><mass value="0.2"/>
      <inertia ixx="1e-4" ixy="0" ixz="0" iyy="2e-4" iyz="0" izz="1e-4"/></inertial>
  </link>
  <joint name="left_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="left_wheel_link"/>
    <axis xyz="0 1 0"/>
    <origin xyz="0 ${wheel_separation/2} 0" rpy="0 0 0"/>
    <limit effort="10" velocity="10"/>
  </joint>

  <link name="right_wheel_link"> <!-- 同上，镜像 -->
    <visual><geometry><cylinder radius="${wheel_radius}" length="${wheel_width}"/></geometry></visual>
    <collision><geometry><cylinder radius="${wheel_radius}" length="${wheel_width}"/></geometry></collision>
    <inertial><mass value="0.2"/>
      <inertia ixx="1e-4" ixy="0" ixz="0" iyy="2e-4" iyz="0" izz="1e-4"/></inertial>
  </link>
  <joint name="right_wheel_joint" type="continuous">
    <parent link="base_link"/><child link="right_wheel_link"/>
    <axis xyz="0 1 0"/>
    <origin xyz="0 ${-wheel_separation/2} 0" rpy="0 0 0"/>
    <limit effort="10" velocity="10"/>
  </joint>
</robot>
```

**几何标定步骤（R1 结束后、R4 前必须做）**：

1. 卷尺量左右轮**中心距**（`wheel_separation`）与轮**外径**（`2×wheel_radius`），拍照留档。
2. 直行 500 mm（`SP −8`，用地面胶带量），对比 `vehiclePosition` 变化：`Δcount/10.8` 应 ≈500 mm；偏差 >2% 说明 `counts_per_meter` 需要重标（见 §11 风险 2）。
3. 手推左轮向前 1 圈，看 `encoder1Count`/`encoder2Count` 哪个在变 → 确定 `left_encoder`；再手推右轮验证。
4. 原地小差速（架空）观察两轮方向，确认“正差模 = 左转/右转”，写进 `yaw_sign`。

### 9.3 `/odom` 计算与协方差

**输入（优先级）**：

1. v1 二进制帧：`enc1`、`enc2`（每帧，20–50 Hz）→ 帧间差分，最优。
2. v0 文本：D 帧列 25/26（1 Hz，太粗，仅做慢速校正）+ G 帧列 2/3（4 Hz）→ 用 `vehiclePosition` 差分算平移，`yaw` 冻结。

**公式（轮式里程，先假设两轮纯滚动）**：

```text
counts_per_meter = 10800.0            # 10.8 count/mm
ds_mm(n)  = -(enc_n - enc_{n-1}) / 10.8        # 负号：count 增加 = 后退
ds        = (ds_left + ds_right) / 2           # 前进为正
dtheta    = (ds_right - ds_left) / wheel_separation    # 右快 → 左转 → +yaw？

x += ds * cos(theta) - 0 * sin(theta)
y += ds * sin(theta)
theta += dtheta
```

> 符号注意：`count 增加 = 后退`（`position_jog.h:47-50` 明确 `position -= 0.5*(d1+d2)`）【可证】。`dtheta` 的正方向、以及 `left_encoder` 的映射**都要靠 §9.2 第 3/4 步实测**，实现时做成参数（`odom_yaw_sign`、`left_encoder`），不要写死。

**协方差初值建议（静止/低速，未标定，仅作起点）**：

| 协方差块 | 初值（对角） | 说明 |
| --- | --- | --- |
| `pose.covariance`（6×6，row-major） | `[1e-4, 1e-4, 0, 0, 0, 1e-2]`（x,y 各 1 cm²；yaw 1e-2 rad²≈0.57°） | yaw 无绝对参考（转向未标定），给大 |
| `twist.covariance` | `[2.5e-5, 1e-3, 0, 0, 0, 1e-1]`（vx 5 mm/s 量级；vy 基本为 0 但给大；wz 大） | vx 来自编码器量化+L PF |
| 编码器信任=1/2（单路） | pose ×10，twist ×4 | 单路可信时差速信息不全 |
| 编码器信任=3（都不可信） | pose ×100，twist ×100，**并停止发布 `/tf` 更新**（保帧率会误导导航栈） | 历史故障：二号编码器曾整段无脉冲【可证：`cfg.h:294-308`】 |

> 【未验证】上述数值是“经验起点”，R4 之前要用 `rosbag record` + 直线/原地转对比实测重估；**上导航栈前不做这步 = 建图缩放漂移**。

### 9.4 `/imu` 构造与限制（**这是“退化 IMU”，必须写清楚**）

| 字段 | 填法 | 依据/限制 |
| --- | --- | --- |
| `orientation` | 只由 pitch 构造四元数：`q=(0, sin(p/2), 0, cos(p/2))`，roll=yaw=0 | 固件只给俯仰角，**没有 roll/yaw**；BMI270 竖装，轴向与 REP-103 不一致，映射【未验证】 |
| `angular_velocity` | `(0, pitch_rate, 0)` | 只给俯仰角速度；`gyroTurnRate` 不在 D 帧里，**yaw 角速度不可得** |
| `linear_acceleration` | 置 0，`covariance[0]=-1` | 固件 D 帧没有 ax/ay/az（只有 `accPitch`/`accelMagnitudeError`），**不能伪造** |
| `orientation_covariance` | `[1e-2, 1e-4, 1e-2]`（rad²） | roll/yaw 未知→大；pitch 量化 0.01° + Kalman |
| 时间戳 | 由 `millis` 映射到主机时钟 | 上电 ms 回绕、节点与固件不同步，需偏移补偿 |

> 结论：**不要**把这路 `/imu` 喂给要求 9 轴/全姿态的消费者；R4 用 `robot_localization` 时按 2D 模式（只取 yaw/pitch + 轮速）配置，且必须做 `imu_pitch_sign` 标定。

### 9.5 为什么先**不**做 EKF / `robot_localization`（ROS1 语境）

> `ros-melodic-robot-localization` 官方有二进制包（`sudo apt install ros-melodic-robot-localization`）【未验证具体包名/依赖】，**能用**；但 v0 先**不融合**，理由如下。R4 再引入，且届时写独立规格。

1. **固件内部已经有一层 IMU+编码器 Kalman**：`vehicleSpeed` 是融合结果（IMU 前向加速度预测 + 编码器修正）【可证：`speed_est.cpp:199-260`】。若再把它当作 odom 输入 `robot_localization` 并与同一颗 IMU 融合，**等于把同一加速度源算两遍**，协方差模型不自洽。
2. **尺度未标定**：轮径/轮距/`counts_per_meter` 未实测，EKF 的 `odom0` 噪声参数没有物理意义（§11 风险 2）。
3. **IMU 是退化的**（§9.4）：没有 yaw 绝对参考、没有三轴线加速度，2D EKF 也只能退化运行。
4. **Nano 算力与上下文成本**：v0 单节点 + 原始 odom 已能满足 R1–R3 验收；先证明“轮式 odom + 命令通道”可用，再引入估计器。

**R4 的引入方式**（届时再写独立规格）：`robot_localization` 的 `ekf_node`（ROS1 Melodic 版），输入 = **编码器纯里程**（本节点 `/odom`）+ 退化 IMU，输出 `odom→base_link`；本节点届时把 TF 发布权移交给 EKF（参数开关），避免双发。

### 9.6 导航栈前置条件（ROS1 `move_base` / `navigation`，R4 门控清单，提前列清）

| # | 条件 | 现状 |
| ---: | --- | --- |
| 1 | **能转向**：`/cmd_vel.angular.z` → 固件差速（`TR` 命令或 `^` 的 ROS 安全版） | ❌ 无（`SP` 不能转向；`^` 有 350 ms 看护、T/U=0） |
| 2 | 轮距/轮径/尺度标定完成，odom 直线 1 m 误差 <2% | ❌ 未标定；三个尺度锚点互相矛盾（§11 风险 2） |
| 3 | 激光雷达（2D LiDAR）+ 安装 tf + `/scan` | ❌ 未采购/未安装 |
| 4 | `map→odom→base_link→laser_link` 全链 TF，`rosrun tf tf_echo map base_link` 可达 | ❌ |
| 5 | `/odom` 20 Hz、丢帧率 <0.1%、协方差合理 | ❌ 需 v1 链路 |
| 6 | Jetson 供电稳定（5 V/4 A 级）+ 急停可达（人/硬件） | 【待确认】 |
| 7 | 整车能稳定直线行驶 ≥10 s（G3 门控 + R2/R3 通过） | ❌ |

> 结论：**ROS1 导航栈不是“接上 ROS 就能跑”**。当前车的可用形态是“一维速度控制 + 姿态遥测”；转向与尺度是硬缺口，R4 必须等固件升级。

---

## 10. 阶段划分（R1 → R4）与验收标准

> 人时 = 纯工程时间（不含等电池/等硬件/等用户决策）；**不含 Melodic 安装与环境自检（一次性 1–2 人时，见 R1 行）**。

### R1 · 只读回放（read-only bridge）

| 项 | 内容 |
| --- | --- |
| **目标** | 在**不发送任何运动命令**的前提下，把 D/G 帧解析成 `/imu`、`/odom`、`/tf`、`/balance_car/state`，并支持离线回放 |
| **前置** | 无硬前置；**离线回放模式不需要车**。有 B2 链路（拔 JDY-23）时可直接读实车；需先装好 Melodic 并通过 §1.5 自检（一次性 1–2 人时） |
| **交付** | `nodes/balance_bridge.py`（`rospy`，含 replay）、`launch/balance_bringup.launch`（XML）、`test/test_parsers.py`、`README_R1.md` |
| **验收** | §8.9 全部命令逐条通过；单测覆盖：D/G 列映射、`mm/s = /1000×1.852`、`mm = /1080`、四元数模长、`state` 长度 25、时间戳单调；`rosbag record` 10 s 回放 2 次结果一致；`rosnode info /balance_bridge` 无订阅者（只读） |
| **工作量** | **6–8 人时**（R1 本体）+ **一次性 1–2 人时**（apt 安装 + 可选 `catkin_make` + 环境自检） |
| **风险** | 列 50/51 单位存疑；既有 `gframe.py` 换算错误会带偏；D/G 帧在 1 Hz/4 Hz 下 `/odom` 很粗（R1 允许） |

### R2 · 只发速度（遥控桥）

| 项 | 内容 |
| --- | --- |
| **目标** | `/cmd_vel` → 限幅/斜率 → `SP`；500 ms 看门狗 → `SP 0`；`/balance_car/estop` 锁存；链路状态机 |
| **前置** | **G0–G5 全过**（§2）；**固件 SP 超时看护**（§5.6 #5）或用户书面接受“断链保持速度”风险；B1 @115200（B2/9600 仅允许架空验证） |
| **交付** | 在 R1 节点上加订阅/服务/安全逻辑；`test/test_sp_mapping.py`；R2 验收记录（含 `SP` 回显、`PAR` 前后对比、bag） |
| **验收** | ① 架空：`cmd_vel 0.005/0.010 m/s` → 回显 `SP ok -2.700/-5.400`；② 地面：车按 `linear.x` 正方向前进、负方向后退，方向与 G2 一致；③ 停发 `/cmd_vel` >500 ms → 一次 `SP ok 0.000`，车减速且保持直立；④ `estop` → 锁存 + `SP 0`；`clear_estop` 后不自动动；⑤ SIGINT → 退出前发 `SP 0`（抓串口日志证明）；⑥ 轮子架空拔串口 → 固件行为符合“已加超时/已知风险”二选一 |
| **工作量** | **8–12 人时**（不含固件改动；固件 §5.6 另 8–16 人时） |
| **风险** | 安全第一：先架空、再垫砖、最后地面；`SP` 饱和（>8）导致“发更大反而更慢”的误解；看门狗与手动 `SP` 调试互相打断 |

### R3 · 闭环速度（ROS 侧验证/慢修正）

| 项 | 内容 |
| --- | --- |
| **目标** | 用 `/odom` 实测速度评估固件速度环；**只有存在持续稳态误差时才加低频 trim**，禁止直接叠一个高频外环（固件内已有 100 Hz 速度环 + 位置环，`cascade.cpp:141-170`） |
| **前置** | R2 通过；odom 尺度标定（§9.2）完成 |
| **交付** | 阶跃/斜坡测试脚本（`cmd_vel` 阶梯 + bag + 分析 CSV）、可选 trim 环（限幅 ≤2 count/50ms、带宽 ≤1 Hz）、R3 报告 |
| **验收** | 阶跃 0→10 mm/s：超调 <20%、稳态误差 <3 mm/s、建立时间 <3 s（【未验证】阈值，R3 首轮实测后再定）；10 min 连续运行无发散、`/odom` 丢帧 <0.1% |
| **工作量** | **10–16 人时** |
| **风险** | 双环打架（ROS 外环 vs 固件内环）；odom 尺度错 → 闭环目标错；车体 1 Hz 摆动被外环放大 |

### R4 · 导航栈前置（ROS1 `navigation` / `move_base`；不包含导航栈本体调参）

| 项 | 内容 |
| --- | --- |
| **目标** | 满足 §9.6 的 7 条前置；其中转向与尺度是硬缺口 |
| **前置** | R3 通过；固件支持差速命令（`TR` 或安全的 `^` 封装）；尺度/轮距/左右映射标定；2D LiDAR 到货安装 |
| **交付** | 完整 URDF（含 laser）、`/scan`、`robot_localization` EKF 配置（接管 TF）、`move_base`/`gmapping`（或 `cartographer`）参数初稿、SLAM 建图记录 |
| **验收** | ① `rosrun tf tf_echo map base_link` 全链可达；② 直线 2 m 往返位姿误差 <5%（【未验证】）；③ 原地 360° yaw 误差 <5°；④ SLAM 建图回环后地图无明显重影；⑤ 遥控 + `move_base` 接管切换安全（急停随时可达） |
| **工作量** | **16–24 人时** + 固件转向 16–24 人时 + 硬件采购/安装 |
| **风险** | 一维平衡车 + `move_base` 的动力学不匹配（默认假设可原地转/低速差速）；转弯时平衡环权限衰减；LiDAR 供电/固定 |

### 阶段门控汇总

| 阶段 | 必须过的门 | 允许的物理动作 |
| --- | --- | --- |
| R1 | 无（离线） | 不接车 / 只读（B2 时车静止、轮子离地更保险） |
| R2 | G0–G5 + SP 超时 | 架空 → 垫砖 → 地面低速 |
| R3 | R2 + 尺度标定 | 地面直线 |
| R4 | R3 + 转向固件 + LiDAR | 全向低速 |

---

## 11. 风险与未决项

### 11.1 最可能卡住的 3 个风险（按优先级）

#### 风险 1（安全，最高）：固件对 `SP` 无链路超时 —— 断链 = 保持最后速度

- **事实**：`speedCmd` 只在 `^` 通路接管、故障清零、`MS` 收缩时被清（`control/cascade.cpp:264-267`）；`SP` 命令写入后**没有超时回零**。`^` 手动通路据文档记载有 350 ms 刷新看护（`docs/turning.md:70`，当前代码未逐行核对），`SP` 没有【可证：`cascade.cpp:264-267`】。
- **后果**：串口线松/STM32 复位/Jetson 断电/节点被杀，车带着最后一条 `SP` 继续跑；ROS 侧看门狗在“节点已死”时无能为力。
- **必须做**：固件加 `SP` 超时（§5.6 #5）；再加一个**人能按到的硬件断电/急停**；R2 全程先架空。
- **备选**：`MS 0.5`（最小速度档）作为“软限速”，但会改变后续行为，不建议长期用。

#### 风险 2（精度）：三个尺度锚点互相矛盾约 5%，且轮距/左右映射未实测

- **事实**：
  - 相机标定：**10.8 count/mm**（`docs/code-walkthrough/01-INTRO.md §5.2`，`cfg.h:291-293`）【历史标定】；
  - 代码注释：编码器 **2048 count/圈**（`control/motor.cpp:418`）【未验证】；
  - 步进几何：1/16 微步 × 200 步/圈 = 3200 微步/圈，**1 微步 = 0.0625 mm** ⇒ 周长 200 mm（`cfg.h:391-393`，且 1750 Hz≈109 mm/s 与该换算自洽）【可证】。
  - 若周长 200 mm：`2048/200 = 10.24 count/mm`，与 10.8 差 **5.2%**；反过来 `10.8×200 = 2160 count/rev`，与 2048 差 **5.5%**。
- **后果**：`/odom` 与 `/tf` 的**尺度**直接偏 5%，1 m 差 5 cm；导航栈建图会整体缩放/重影，且 EKF 参数全失真。
- **必须做**：§9.2 的三步实测（500 mm 直行对 `vehiclePosition`、手推一圈对编码器计数、卷尺量轮距），把 `counts_per_meter`、`wheel_separation`、`left_encoder`、`yaw_sign` 全部标定后再进 R4。**不要**拿本文的推算值上导航栈。

#### 风险 3（进度/平台）：前置门控与环境都未确认，R2+ 可能整段被卡

- **事实**：固件 `a83da61` **尚未烧录**（电池没电）；`BODY_FORWARD_SIGN` 当前是**标定前占位值 -1**（`cfg.h:237-246`）；平台已确认（Ubuntu 18.04.6 / JetPack 4.6 / arm64 → ROS 1 Melodic），但 **Melodic 是否已装、`bionic` 源是否还有包** 未验证（§1.3）。
- **后果**：G0–G3 全不过 → R2 无法开始；R1 之前还有一次性环境成本 **1–2 人时**（apt + 自检，§10）。
- **缓解**：① **先做 R1 离线回放**（不需要车和门控）；② 同时安装 Melodic 并跑 §1.5 自检；③ 电池到位后按 `SPEC-sign-convention.md §2` 一次性做完 G1–G3（约 5 分钟物理测试 + 记录）。

### 11.2 其它风险与未决项（清单）

| # | 项 | 影响 | 处理 |
| ---: | --- | --- | --- |
| 1 | D 帧列 50/51 单位（`0.001°` vs “档位×1000”） | `/state` 索引 19/20 错 | R1 现场对一次；对不上先置 NaN |
| 2 | `software/ros/gframe.py` 速度换算缺 ×1.852 | 所有速度偏 46% | R1 重写换算 + 单测（§4.5） |
| 3 | 二号编码器历史整段无脉冲 | odom 跳变/漂移 | 用列 62 分级协方差；R1 起记录信任位 |
| 4 | 两个 TX 抢线（B2 忘拔 JDY-23） | 乱码/无数据 | 接线检查表 + 只断信号线不算 |
| 5 | USB-TTL 误设 5 V | 损坏 STM32 RX | 接线前用万用表量 TX 电平 |
| 6 | 9600 上做 20 Hz | 帧被回显挤掉 | 强制 115200（B1）或砍 D/G（§6.4） |
| 7 | `float32` 时间精度 / `millis` 回绕 | 时间戳跳变 | 用 header.stamp + 回绕补偿 |
| 8 | Melodic `bionic` 源已 EOL，可能下线/缺包 | 装不上 | 先 `apt-cache policy` 验证；失效再考虑附录 B（ROS 2）或源码编译【未验证】 |
| 9 | Nano 4 GB 内存 + rviz/Gazebo | OOM | 车上不跑 rviz/Gazebo，只跑 `roscore` + 单节点 |
| 10 | 车上无 5 V/4 A 供电 | 掉电重启 | 单独 DC-DC；【待确认】电池规格 |
| 11 | `angular.z` 无通路 | 导航栈不可用 | R4 前固件加 `TR`；R2/R3 明确忽略并 WARN |
| 12 | `SAVE/LOAD/DEF` 被误发 | 参数/闪存被改 | 代码层白名单（§3.5） |
| 13 | BLE 与 ROS 抢控制权 | 指令打架 | 同一时刻只允许一个控制源；v1 加控制权互斥（未实现） |
| 14 | 本规格所有“推荐值”未经实车验证 | 参数方向对、数值可能偏 | 全部标【未验证】；R 阶段逐项实测替换 |

---

## 12. 附录 A：证据索引与既有资产

### 12.1 证据索引（本规格引用的源码位置）

| 主题 | 位置 |
| --- | --- |
| D/G 帧定义、单位、列清单、TX 预算 | `software/firmware/src/panel/telemetry.cpp:14-18, 46-85, 119-147, 163-336`；`panel/telemetry.h:4-21` |
| 命令协议、解析优先级、SP/MS/K/I/…、符号自检 | `software/firmware/src/panel/cmd.cpp:1-136, 143-284, 285-408`；`panel/cmd.h:1-77` |
| 引脚/波特率/控制周期/限幅/符号常量 | `software/firmware/src/core/cfg.h:16-70, 92-94, 186-214, 234-250, 291-393` |
| 位置符号（count 增加=后退） | `software/firmware/src/remote/position_jog.h:18-52`；`position_jog.cpp:4-9` |
| 速度符号/编码器信任/Kalman 融合 | `software/firmware/src/control/speed_est.cpp:10-14, 38-41, 199-260` |
| 速度环/位置环/`speedCmd` 清理 | `software/firmware/src/control/cascade.cpp:118-170, 191-290` |
| 电机混控（共模±差模）与编码器 ISR | `software/firmware/src/control/motor.cpp:374-398, 407-423` |
| 主循环 400 Hz、遥测分频、倒地保护 | `software/firmware/src/main.cpp:282-401` |
| 符号标定步骤与验收 | `docs/refactor/SPEC-sign-convention.md:8-53` |
| 转向/差速/`^` 看护 | `docs/turning.md:18, 22-37, 66-79` |
| Jetson 链路 bring-up（历史） | `docs/validation/analysis/20261113-ROS-PLAN-JETSON.md` |
| 既有 Python 桥接骨架（ROS 版本无关） | `software/ros/{README.md, gframe.py, backends.py, car_state_node.py, car_cmd_node.py}` |

### 12.2 与既有 `software/ros/` 骨架的关系

| 既有资产 | 处理 |
| --- | --- |
| `backends.py:UartBackend`（termios，9600/115200） | **复用**；补 `115200` 常量健壮性（现在用 if/else 只认 9600/否则 115200）与重连逻辑 |
| `gframe.py:parse_gframe` | **复用解析骨架**，按 §4.5 修换算 + 扩展 D 帧解析 |
| `car_state_node.py` / `car_cmd_node.py` | **不建议直接沿用**：话题名 `/car/state`、`/car/cmd` 与本文契约（`/imu`、`/odom`、`/balance_car/state`、`/cmd_vel`）不一致；命令白名单过宽（含 `O/^/L/P/…`）。建议在 R1 里重写为 `balance_bridge.py`，把旧节点保留为调试工具 |
| `README.md` 的“为什么不用自定义 msg” | 结论**保留**（§8.6 同样理由） |

### 12.3 待用户确认清单（规格不写死）

1. 平台已确认（Ubuntu 18.04.6 / JetPack 4.6 / arm64 / 93 GB 可用 / `/opt/ros` 为空）；剩余：Melodic 是否装上、`bionic` 源是否还有包（§1.3）。
2. 串口硬件与 udev 固定名（USB-TTL 型号 / VID:PID）。
3. 链路：先 B2（拔 JDY-23，零固件改动）还是直接排 B1（新增 USART，115200）？
4. 固件是否现在加：`SP` 超时 + `ST` + `TR`（转向）——这三项决定 R2/R4 能否开工。
5. 是否采购/加装 2D LiDAR（R4 前置）。
6. 车端 5 V/4 A 供电方案与电池规格。
7. 节点是否做成 catkin 包（v0 默认不建包，`python3` 直接跑）。

### 12.4 修订记录

| 版本 | 日期 | 变更 |
| --- | --- | --- |
| v0.2 | 2026-11-25 | **改 ROS1 Melodic 主线**：平台实测 Ubuntu 18.04.6（bionic）/ aarch64 / 93 GB / `/opt/ros` 为空 ⇒ 原生 `ros-melodic-ros-base`（含官方源与清华镜像两套安装命令）；删除 Docker Humble 主线（移入附录 B）；§2 G6 / §6 措辞 / §7–§12 全部改 ROS1 语境；§8 架构 `rclpy→rospy`、QoS→队列/`tcp_nodelay`、launch `.py→.launch` XML；§8.9 验收命令改 `rostopic/rosrun tf/rosbag/roswtf/rosnode`；§10 环境成本 4–6h→**1–2h（apt + catkin_make）**、R1 仍 6–8 人时；新增**附录 B（未来迁移 ROS 2）** |
| v0 | 2026-11-25 | 首版：目标平台从“Windows PC”改为 Jetson Nano + ROS 2 Humble；链路定为**有线串口**（新增 USART @115200 为推荐，复用 USART3 为过渡）；新增协议 v1 二进制帧草案与带宽账；新增 R1 接口清单、URDF/odom/协方差、R1–R4 门控与工作量 |

---

## 附录 B：未来迁移 ROS 2（**当前不做**，仅作迁移地图）

> 本文主线是 **ROS 1 Melodic**（平台实测 Ubuntu 18.04.6 / JetPack 4.6）。ROS 2（Humble 起）要求 **Ubuntu 22.04**，18.04 无法原生安装。因此迁移的前提是**换平台或容器化**。**§5 链路方案、§6 二进制协议、§4 遥测映射、§9 odom/URDF 与 ROS 版本无关，可原样复用**；需要重写的只有节点宿主层（`rospy`↔`rclpy`）、launch 与“QoS/队列”配置。

### B.1 迁移触发条件（满足任一才考虑）

1. 需要 **nav2**（ROS 2 导航栈）而不是 ROS 1 的 `move_base`；
2. 需要 DDS 发现、ROS 2 工具链或与 ROS 2 生态设备对接；
3. 换板（Orin + JetPack 5/6）或愿意在 Nano 上跑 Docker。

### B.2 两条迁移路径

| 路径 | 前提 | 代价 | 说明 |
| --- | --- | --- | --- |
| **A. 换板**（推荐，若真要迁移） | Orin Nano/NX + JetPack 5（20.04 → Foxy 原生）/ JetPack 6（22.04 → **Humble 原生**） | 硬件成本 | 最省事；22.04 可 `apt install ros-humble-ros-base` |
| **B. 现板 Docker** | 保留 JetPack 4.6 + 装 Docker | 镜像 1.5–2.5 GB、串口直通、无开机自启 | 【未验证】4.9 内核跑 jammy 用户态容器；纯 `rclpy` CPU 节点一般可用 |

Docker 路径（**仅附录参考，非主线**）：

```bash
# 官方多架构镜像（arm64 自动选取）；arm64v8/ros 为社区重标签，更新可能滞后
docker run --rm ros:humble-ros-base bash -lc "printenv ROS_DISTRO && ros2 pkg list | head -3"
docker run -it --rm --network host --device=/dev/ttyUSB0 --group-add dialout \
  -v ~/balance_ros:/ws -w /ws ros:humble-ros-base
# 说明：--network host=DDS 发现；--device=串口直通；--group-add dialout=串口权限；不需要 GPU/nvidia-container
```

### B.3 代码迁移映射

| ROS 1（本文） | ROS 2（Humble） | 备注 |
| --- | --- | --- |
| `rospy` | `rclpy` | 节点/发布/订阅/服务 API 重写 |
| `catkin_make` / catkin 包 | `colcon build` / ament 包 | 或继续用“零构建 python3 脚本” |
| `.launch` XML | `launch.py`（ROS 2 也支持 XML launch） | 参数写法不同 |
| `queue_size` / `tcp_nodelay` | **QoS profile**（`qos_profile_sensor_data` 等） | 本规格 §8.5 的队列策略需翻译成 QoS |
| `tf.TransformBroadcaster` | `tf2_ros.TransformBroadcaster` | URDF/坐标系不变 |
| `rosparam` / `_name:=value` | 节点参数（`declare_parameter`/`get_parameter`） | 参数表 §8.4 可平移 |
| `rosbag` | `rosbag2` | 录制/回放命令不同 |
| `move_base` / `gmapping` | nav2 / `slam_toolbox` | R4 目标栈整体替换 |
| `rostopic`/`rosrun`/`rosnode` | `ros2 topic`/`ros2 run`/`ros2 node` | 验收命令需重写（见下） |

### B.4 迁移后最小验收（与本文 R1 对应）

```bash
ros2 topic hz /imu                 # v0 链路 ≥3.5 Hz；v1 链路 ≥19 Hz
ros2 run tf2_ros tf2_echo odom base_link
ros2 topic echo /balance_car/state --once    # Float32MultiArray 长度 25
ros2 bag record -o /tmp/r1 /imu /odom /tf /balance_car/state
```

> 同一份离线原始行（`logs/r1_raw.txt`）分别喂给 ROS 1 / ROS 2 版节点，输出的位姿/姿态序列应逐帧一致（容差 ≤1e-6），作为迁移正确性的判据。


