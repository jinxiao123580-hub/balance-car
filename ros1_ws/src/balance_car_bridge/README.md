# balance_car_bridge —— 平衡车串口 → **ROS 1 Melodic** 桥（R1）

> **本包是 ROS 1（Melodic / catkin / rospy）版，不是 ROS 2。**
> 目标机：Jetson Nano，Ubuntu 18.04.6 LTS（JetPack 4.6，arm64，系统 Python 3.6.9）。
> 本包不改固件、不烧录；协议解析器在**没有 ROS** 的宿主机上也能跑（pytest / 回放自检）。

STM32F407 平衡车通过串口发 ASCII 遥测（D 帧 1 Hz / G 帧 4 Hz），本包发布：

| 话题 | 类型 | 触发 |
| --- | --- | --- |
| `/imu` | `sensor_msgs/Imu` | G 帧（≈4 Hz） |
| `/odom` | `nav_msgs/Odometry` | G 帧（≈4 Hz） |
| `/tf`（`odom`→`base_link`） | `tf2_ros.TransformBroadcaster` | G 帧（≈4 Hz） |
| `/balance_car/state` | `std_msgs/Float32MultiArray` | 每个 D/G 帧（≈5 Hz） |

命令通路（R1 最小闭环）：`/cmd_vel`（`geometry_msgs/Twist`）→ 限幅 → 固件 `SP`；
0.5 s 无 `/cmd_vel` 自动 `SP 0`；服务 `~estop`（`std_srvs/Trigger`）→ **先 `ST`、再 `SP 0`（双保险）**。
`ST` 是 **v0.3 固件（2026-11-25 commit `8727178`）** 的整词急停：清速度指令/运动积分 + 两路 STEP
立即停，下一拍直立 PD 重新接管（车原地站住、不断电）。**旧固件**对 `ST` 回 `ERR:unknown cmd`
（节点按 warning 记录，无害），回退由随后的 `SP 0` 完成。固件另有 SP 链路 500 ms 超时看护
（`SP_CMD_TIMEOUT_MS=500`），是主机看门狗之外的第二层保护。

---

## 1. 目录

```text
ros1_ws/                                   # catkin 工作区
└── src/balance_car_bridge/                # catkin 包
    ├── package.xml                        # format 2；rospy/sensor_msgs/nav_msgs/tf2_ros/std_srvs...
    ├── CMakeLists.txt                     # catkin_python_setup + catkin_install_python
    ├── setup.py                           # catkin_python_setup 的入口（py2/py3 通用）
    ├── README.md
    ├── src/balance_car_bridge/
    │   ├── __init__.py
    │   ├── protocol.py                    # 纯标准库解析器（D/G 帧，py2.7+py3.6）
    │   └── command.py                    # cmd_vel→SP + ST 急停常量（符号/限幅/格式化，py2.7+py3.6）
    ├── scripts/balance_car_bridge_node.py # rospy 节点（shebang `#!/usr/bin/env python`）
    ├── launch/bridge.launch               # XML launch（launch-arg 覆盖 config/bridge.yaml）
    ├── config/bridge.yaml                 # 默认参数（私有参数 ~port 等）
    ├── tools/replay.py                    # 无车回放；--dry-run 可完全离线
    └── test/test_protocol.py              # pytest：真实日志回归 + 命令映射 + 3.6 语法自检
```

---

## 2. 平台 / 解释器（先看这一节）

* Jetson 是 Ubuntu 18.04 + JetPack 4.6，官方配套 ROS 是 **Melodic**。
* **Melodic 官方 apt 二进制里的 rospy 是 Python 2.7**；`python3-rospy` 在 bionic 源里
  不一定存在（社区结论：[ros-melodic specifically targets 2.7](https://stackoverflow.com/posts/75401466/timeline)、
  [在 Kinetic/Melodic 中使用 Python 3](https://www.jianshu.com/p/01b056eb2647)）。
* 因此本包做成 **Python 2.7 + Python 3.6 双兼容**（无 f-string/类型注解/dataclass/walrus），
  两条解释器路径都能跑同一份源码；`protocol.py` / `command.py` / `tools/replay.py`
  在宿主机（无 ROS）也能 import。

### 2.1 现场探测：到底哪条 rospy 可用（二选一，哪条通走哪条）

```bash
python3 -c "import rospy; print('py3 rospy ok')" 2>&1 | tail -1
python  -c "import rospy; print('py2 rospy ok')" 2>&1 | tail -1
ls /opt/ros/melodic/lib/python3/dist-packages/rospy 2>/dev/null && echo "py3 site ok"
ls /opt/ros/melodic/lib/python2.7/dist-packages/rospy 2>/dev/null && echo "py2 site ok"
```

* 只有 `py2 rospy ok` → 用系统默认 `catkin_make`（Python 2.7），节点也跑在 py2。
* 如果确实有 py3 rospy（少数自编译/第三方源）→
  `catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3`，节点跑在 py3.6。
* **两条都不通** → 先解决 rospy 安装（这是平台问题，不是本包问题）；本包代码本身两条都支持。

启动时节点会打印 `Python <version>（可执行文件 <sys.executable>）`，验收第一眼先看这行。

---

## 3. 安装（Jetson 18.04）

### 3.1 ROS Melodic apt 源与 key（Melodic 已 EOL，bionic 源仍可用/可能只读）

```bash
sudo sh -c 'echo "deb http://packages.ros.org/ros/ubuntu $(lsb_release -sc) main" \
  > /etc/apt/sources.list.d/ros-latest.list'
curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  | sudo apt-key add -
sudo apt update
```

### 3.2 ROS 包（按 §2.1 探测结果装 py2 或 py3 的 rospy）

```bash
sudo apt install ros-melodic-ros-base ros-melodic-tf2-ros ros-melodic-tf
source /opt/ros/melodic/setup.bash

# 串口（两条路径都写）：
sudo apt install python3-serial      # 走 py3（若 python3-rospy 可用）
sudo apt install python-serial       # 走 py2（Melodic 官方二进制默认路径）

# py3 rospy 若 apt 没有，只能源码/第三方方式装（本包不负责提供，见 §2.1）
```

### 3.3 串口权限与接线

```bash
ls -l /dev/ttyUSB0 /dev/ttyTHS1 2>/dev/null   # 预期 root:dialout
id | tr ',' '\n' | grep dialout
sudo usermod -aG dialout "$USER"               # 必须重新登录
```

* USB-TTL 适配器：`/dev/ttyUSB0`；Jetson 40-pin UART1：`/dev/ttyTHS1`（3.3V TTL，**不接 5V**）。
* **JDY-23 蓝牙模块也占 PB10/PB11**，接 Jetson 前必须拔掉，否则两个 TX 抢线。
* 现场先确认能收到文本帧：`timeout 3 cat /dev/ttyTHS1` → 应看到 `D,`/`G,` 开头的行。
* udev 固定名（可选）：`/etc/udev/rules.d/99-balance-car.rules`
  `SUBSYSTEM=="tty", ATTRS{idVendor}=="0403", ATTRS{idProduct}=="6001", SYMLINK+="balance_car", MODE="0660", GROUP="dialout"`
  （VID/PID 用 `udevadm info -a -n /dev/ttyUSB0 | grep -E 'idVendor|idProduct'` 查）

### 3.4 编译与运行

**部署前必做（硬性步骤）**：**从 Windows 用 scp 部署后必须 `chmod +x scripts/*.py`**
（scp 不保留 Unix 执行位）；若用 git 部署（Linux 上 `git clone` / `git checkout`）则不需要，
仓库已记录 755。漏掉这一步 `roslaunch` 会直接报
`Cannot locate node of type [balance_car_bridge_node.py] in package [balance_car_bridge].
Make sure file exists in package path and permission is set to executable (chmod +x)`，
节点起不来（2026-11-25 在 Jetson 上实测踩过）。现成命令：

```bash
chmod +x ~/ros1_ws/src/balance_car_bridge/scripts/*.py
```

```bash
cd ros1_ws
catkin_make                     # py2 路径（Melodic 默认）；py3 路径见 §2.1
source devel/setup.bash

# 实车（USB-TTL）；注意 baud 必须与固件一致
roslaunch balance_car_bridge bridge.launch port:=/dev/ttyUSB0 baud:=9600

# Jetson 40-pin UART1
roslaunch balance_car_bridge bridge.launch port:=/dev/ttyTHS1 baud:=9600
```

> **波特率**：默认 `9600 8N1`，与当前固件 `software/firmware/src/core/cfg.h` 的
> `BT_BAUD = 9600`（`telemetry.cpp` 的 `begin()` 用的就是它，BLE/JDY-23 阶段）一致。
> **未来改有线 UART 时**：先把 `cfg.h` 的 `BT_BAUD` 改成 115200，再把 `config/bridge.yaml`
> 与 launch 的 `baud` 改成 115200（两边必须同步）。波特率不对时节点会打印
> “行缓冲超过 8192 B 仍无换行…检查波特率”的警告，而不是解析出乱数据。

### 3.5 参数（`config/bridge.yaml` / launch-arg 可覆盖）

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `~port` | `/dev/ttyUSB0` | 串口设备（排针 UART 用 `/dev/ttyTHS1`） |
| `~baud` | `9600` | 8N1；与固件 `BT_BAUD=9600`（BLE 阶段）一致；未来有线 115200 需固件同步改 |
| `~frame_id` | `base_link` | `/odom.child_frame_id`、`/tf` child、`/imu.header.frame_id` |
| `~odom_frame` | `odom` | `/odom.header.frame_id`、`/tf` parent |
| `~publish_rate` | `20.0` | rospy.Timer 频率，须 ≥ D1+G4=5 Hz |
| `~input_topic` | `""` | 非空 → 回放模式，不开串口 |
| `~reconnect_backoff` | `1.0` | 串口断线重连退避秒 |
| `~cmd_vel_topic` | `/cmd_vel` | 速度命令订阅话题 |
| `~cmd_vel_timeout` | `0.5` | 看门狗：超时发 `SP 0`（秒） |
| `~cmd_vel_rate` | `10.0` | 命令下发最高频率 Hz（9600 波特下必须节流） |
| `~max_sp` | `8.0` | SP 限幅（count/50ms，+ = 后退）≈14.8 mm/s |

---

## 4. 验收命令（ROS 1）

```bash
rostopic list                      # 应含 /imu /odom /balance_car/state /tf
rostopic hz /imu                   # 预期 ≈4 Hz（G 帧速率）
rostopic hz /odom                  # 预期 ≈4 Hz
rostopic echo /odom -n1            # pose.position.x 单位 m；twist.linear.x 单位 m/s
rostopic echo /balance_car/state -n1
rostopic hz /tf                    # 预期 ≈4 Hz（odom -> base_link）
rostopic echo -n1 /tf              # 应看到 frame_id: odom / child_frame_id: base_link；
                                   # translation.x 随车速变化、rotation 恒单位四元数
rosbag record -O /tmp/r1.bag /imu /odom /balance_car/state /tf
```

> **为什么这里不用 `rosrun tf tf_echo`**：Jetson 18.04 / Melodic 只装了 `ros-melodic-tf2`，
> `tf` 包（含 `tf_echo`）未安装，`rosrun tf tf_echo odom base_link` 会直接报
> `[rospack] Error: package 'tf' not found`（2026-11-25 实测）；`tf2_echo` 属 `tf2_tools`，默认也没装。
> 所以默认验收路径用 `rostopic hz/echo /tf` 即可，**不需要装任何包**。
> 如需 `tf_echo` 交互式持续查看：装 `ros-melodic-tf2-tools` 后用
> `rosrun tf2_tools tf2_echo odom base_link`（或装 `ros-melodic-tf` 用 `rosrun tf tf_echo odom base_link`）。

`/balance_car/state` 数组布局（`node.STATE_LAYOUT`）：
`[pitch_deg, target_balance_angle_deg, vehicle_speed_mm_s, final_balance_output_hz,
fall_stop_count, device_ms]`。

---

## 5. 命令通路（安全相关，务必读）

* `/cmd_vel` 只取 `linear.x`（m/s，+ = 前进）；映射集中在 `command.py`：
  `SP = -linear.x × (1000 / 1.852)` —— **固件接口 `SP>0 = 后退`**，这是全包唯一取反点。
* 限幅：`~max_sp`（默认 8 count/50ms ≈ 14.8 mm/s）。固件自己还有默认 30 的上限，
  但 R1 不依赖它。**别盲目放大 `max_sp`**：固件注释里 SP=8 已是速度环临界起步档。
* 看门狗：`~cmd_vel_timeout`（0.5 s）内没有 `/cmd_vel` → 发一次 `SP 0`；串口重连成功时
  也会先发 `SP 0`；节点退出时发 `SP 0`。v0.3 固件自身也有 **SP 链路 500 ms 超时看护**
  （`speedCmd != 0` 且 500 ms 无新 SP → 固件清速度指令/运动积分），主机看门狗是第二层。
* 急停：`rosservice call /balance_car_bridge/estop` → **先 `ST`、再 `SP 0`（双保险）**。
  `ST` 是 v0.3+ 固件的整词急停（清速度指令/运动积分 + 两路 STEP 立即停，下一拍直立 PD
  重新接管、车原地站住）；**旧固件**会回 `ERR:unknown cmd`（节点记 warning，无害），
  `SP 0` 仍把速度指令归零。注意 `~estop`/`ST` 都**不是 latch**：再次收到 `/cmd_vel`
  会重新动，联调务必让车悬空/垫起。
* `angular.z` 被忽略（固件转向环 T/U=0 关闭），只在日志里按 10 s 节流告警。
* 串口写和串口读在同一后台线程上用一把写锁串行化；写失败只告警并等读线程重连，不阻塞 ROS 回调。
  命令回显（`SP ok ...`）会被识别为“非遥测行”，不计坏帧。

---

## 6. 无车自测：真实日志回放

节点支持 `~input_topic`：非空时不打开串口，改为订阅 `std_msgs/String`（每行一条遥测文本），
解析/发布管线与实车完全相同。

```bash
# 终端 A：节点走回放模式
roslaunch balance_car_bridge bridge.launch input_topic:=/balance_car/replay_lines
# 终端 B：回放 2026-11-23 A 阶段真机混合日志（--rate 单位：行/秒，真机节奏约 5）
python3 $(rospack find balance_car_bridge)/tools/replay.py \
    --file <repo>/docs/validation/analysis/20261123-phaseA/static20.log --rate 5
# 终端 C
rostopic hz /imu          # ≈4 Hz（rate=5 行/s 时）
```

**宿主离线自检（不需要 ROS、不需要串口，py2.7/py3.6 都行）**：

```bash
python3 tools/replay.py --file <log> --dry-run   # 打印 D/G/坏行计数，退出码 0=全部可解析
python  tools/replay.py --file <log> --dry-run
```

---

## 7. 协议与单位（事实来源：`software/firmware/src/panel/telemetry.cpp`）

* L15：`10.8 编码器 count = 1 mm；1 count/50ms = 20 count/s = 1.852 mm/s；×100 字段 = 0.01，×1000 字段 = 0.001`
* L163-L250：`sendSlow()` D 帧 1 Hz / **74 个数值列**
* L312-L338：`sendFast()` G 帧 4 Hz / **8 个数值列**

G 帧列（1 起）：`millis / vehiclePosition(×100 count) / vehicleSpeed(×1000 count/50ms) /
pitch(×100 deg) / targetBalanceAngle(×100 deg) / finalBalanceOutput(Hz) /
manualForward.requested(×1000 deg) / btRxBytes(B)`。

D 帧 74 列全部映射在 `protocol.D_COLUMNS`（列号/名称/缩放/单位）；关键列：
**3 = gyro_pitch_rate(0.01°/s)、17 = vehicleSpeed、23 = vehiclePosition、44 = fall_stop_count**。

| 量 | 公式 | 例 |
| --- | --- | --- |
| 位置 mm | `vehicle_position字段 / 1080` | `-63450 → -58.75 mm` |
| `/odom x` | `字段 / 1080000`（m） | `-63450 → -0.05875 m` |
| 速度 mm/s | `字段 / 1000 × 1.852` | `-11321 → -20.964 mm/s` |
| `twist.linear.x` | `字段 / 1000 × 1.852 / 1000`（m/s） | `-11321 → -0.020964 m/s` |
| 倾角 | `字段 × 0.01`（deg） | `298 → 2.98°` |

**时间戳**：固件 `millis()` 与主机不同源；`header.stamp` 用**主机接收时刻**，
固件原始毫秒值只放在 `/balance_car/state[5]`（`device_ms`）。不做时钟同步/插值。

**D/G 采样时刻不同**：同一 `millis` 的 D 帧与 G 帧 `pitch` 实测可差约 0.5°；
`/balance_car/state` 逐帧发，不做对齐。运动话题只由 G 帧触发（只有 D 帧的日志只有 state）。

---

## 8. 测试

```bash
cd ros1_ws/src/balance_car_bridge

# 宿主 Python 3.6（任务验收；需 python3-pytest 或 pip3 install pytest）
python3 -m pytest test/test_protocol.py -v

# 宿主 Python 2.7（只有 Melodic 官方 rospy 的机器；需 python-pytest）
python  -m pytest test/test_protocol.py -v
```

覆盖：

* 黄金帧：真实日志 `static20.log` 前两行（G/D 各一帧）逐字段校验列号/缩放/物理量；
* 真实日志回归：`docs/validation/analysis/20261123-phaseA/*.log` 全部 **899 行/899 帧**
  逐行解析成功、无 NaN、字段在物理合理区间、同文件内固件 `millis()` 不倒退；
* 容错：CRLF、空行、大小写、缺列、非整数、行尾逗号、超长行都返回 `None`；
* 前向兼容：固件以后加列时老列仍按表解析；
* 预留接口：`parse_binary_frame()`（协议 v1：magic+CRC16）签名存在且显式 `NotImplementedError`；
* 单位换算与 `cmd_vel → SP` 符号/限幅/格式化（`SP>0=后退`，前进必须为负）；
* 源码 3.6 语法自检：对 protocol/command/node/replay/setup 逐个
  `ast.parse(source, feature_version=(3, 6))`（该 API 需 py3.8+，py2/3.6 宿主上自动 skip）。

日志目录不随包安装，可用 `BALANCE_CAR_LOG_DIR=<dir>` 覆盖；目录不存在时相关用例 `skip`。

关于 Python 2.7 的说明（诚实记录）：

* 本机（Windows）**没有 python2 解释器**，因此没有实跑 `python2 -m pytest` /
  `python2 -m py_compile`；交付前用 **Python 3.6 的 `ast.parse(feature_version=(3,6))`**
  做了 3.6 语法自检，并用 `lib2to3` 的 **Python 2 语法解析** + 人工排查
  （禁 f-string、类型注解、dataclass、walrus）做了语法级检查。
* 在 Jetson（18.04 自带 Python 2.7）上第一次跑 py2 路径时，如遇语法/运行问题，
  先看 `python -m py_compile` 的报错行——本包已避免 3.x 专有语法，残留问题更可能是
  pyserial/rospy 版本差异，而不是业务代码。

---

## 9. 已知限制

1. **波特率跟随固件阶段**：默认 **9600**（当前固件 `BT_BAUD=9600`，BLE/JDY-23 阶段）。
   未来改有线 UART 时，固件 `cfg.h` 与 `config/bridge.yaml`/launch 必须同步改到 115200。
2. **R1 的 `/imu` 角速度只有 1 Hz、且无加速度计**（明确设计，不是 bug）：陀螺只在 D 帧（列 3），
   G 帧没有；4 Hz 的 `/imu` 里 `angular_velocity.y` 是最近 D 帧值（最多约 1 s 旧），
   `linear_acceleration` 全置 0 且协方差对角线 `-1`（未知）。
   **R2 起用协议 v1 二进制帧**（G 帧带陀螺/加速度或提高帧率 + CRC）把 `/imu` 提到 **20~50 Hz**。
3. **`/odom` 只有一维**：无 yaw/roll 测量 → `pose.orientation` 恒单位四元数、y=0、协方差大值；
   不能当 2D 航迹推算用。
5. **方向符号未标定**：固件 `BODY_FORWARD_SIGN` 仍待实测（`docs/refactor/SPEC-sign-convention.md`），
   本包按 `vehicle_position` 原符号发布；SP 通路的方向按固件接口注释固定（SP>0=后退），
   但**实车首次联调必须把车垫起确认轮子转向**再落地。
6. **标度依赖编码器标定**（10.8 count/mm、1 count/50ms=1.852mm/s），换轮径/细分/编码器需重标；
   交接记录里第二路编码器曾间歇无计数、两轮尺度未统一 —— 做 `/odom` 前要修。
7. **无 CRC/校验**：解析器只靠“标签+列数+全整数”过滤坏帧，节点日志统计坏行数。
8. **急停不是 latch**：`ST` 是 v0.3 固件起的命令级瞬时急停（旧固件无 `ST`，回 `ERR:unknown cmd`，
   节点记 warning）；`~estop` 双发 `ST`+`SP 0`。收到新的 `/cmd_vel` 会恢复运动，不是安全闩锁。
9. **回放模式没有串口**：此时 `/cmd_vel`、`~estop` 会告警“命令未下发”，属预期。
10. **未在真机/Jetson 上验证**：本机无 ROS，已通过 pytest、`py_compile`、
    `ast.parse(feature_version=(3,6))` 与“伪造 rospy/pyserial”的节点管线桩测试；
    首次上 Jetson 按 §4 的命令逐条验收。
11. **Melodic 官方 rospy 是 py2.7**，`python3-rospy` 未必可装；见 §2.1 探测与 §10 风险。

---

## 10. 风险与下一步（R1 上 Jetson 还缺什么）

* **最高优先级：确认解释器路径**（§2.1）。若只有 py2 rospy：用默认 `catkin_make` +
  `python-serial` 即可跑本包（代码已双兼容）；若想用 py3，需要先解决 py3 rospy 来源。
* **真机接线/波特率**：拔 JDY-23 → 接线 → `timeout 3 cat` 看到 `D,/G,` → 再 launch；
  确认首行日志里的 Python 版本、`串口已连接`、`统计：行/坏行`。
* **方向标定**：先垫起车，`rostopic pub /cmd_vel ... linear.x: 0.001` 看 SP 符号与轮子方向，
  确认固件 `BODY_FORWARD_SIGN` 后再落地；同时核对 pitch 符号与 ROS REP-103。
* **验收留证**：`rostopic hz/echo`（tf 用 `rostopic hz/echo /tf`，本机无 `tf`/`tf2_tools` 包，见 §4）、
  拔插 USB 看自动重连、`rosbag record` 存证。
* **数据率**：R2 起用协议 v1 二进制帧（G 帧带陀螺/加速度或提高帧率 + CRC），
  把 `/imu` 从 R1 的 1 Hz 角速度提到 20~50 Hz；否则 `/imu` 角速度永远 1 Hz。
* **固件版本**：R1 v0.2 适配固件 v0.3（commit `8727178`，含 `ST` 与 SP 500ms 超时）。
  刷旧固件时 `~estop` 的 `ST` 会回 `ERR:unknown cmd`（节点 warning，`SP 0` 仍生效），可正常退化为旧行为。
* **网络**（Jetson 跑节点、PC 看 RViz）：ROS 1 用 `ROS_MASTER_URI`/`ROS_IP` 指向 Jetson；
  Melodic 无需 DDS 配置。
* **运行方式**：按仓库约定后台进程默认不开机自启；需要长期运行用 `roslaunch` 手动起，
  或经用户同意后再写 systemd。

---

## 11. 变更记录

* 2026-11-25 **v0.2**（跟随固件 v0.3，commit `8727178`）：
  - `~estop` 改为 **先 `ST` 再 `SP 0` 双保险**；旧固件对 `ST` 的 `ERR:unknown cmd` 回显
    由节点按 **warning** 节流记录（不是 error，不刷屏）。
  - 默认波特率改为 **9600**（与当前固件 `BT_BAUD` 一致）；README 写清“BLE 阶段 9600 /
    未来有线 115200（需固件 `cfg.h` 同步改）”。
  - README/注释明确：**R1 阶段 `/imu` 角速度 1 Hz、无加速度计**是设计取舍；
    R2 起用协议 v1 二进制帧提到 20~50 Hz。
* 2026-11-25 **v0.1**：R1 ROS 1 Melodic 版初版（catkin 包；protocol/command 纯标准库双兼容；
  rospy 节点 + /cmd_vel→SP + 看门狗 + ~estop；launch/config/replay/pytest）。
  未上真机，仅以 2026-11-23 phaseA 真机日志做解析回归。
