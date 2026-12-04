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
| `/balance_car/raw_cmd`（**订阅**） | `std_msgs/String` | 默认禁用；启用且已接管后只接受 `?` / `!` 只读查询（见 §5.1） |
| `/balance_car/reply`（**发布**） | `std_msgs/String` | 每条固件回显一行（`PAR:/SP ok/ERR:`）+ 仲裁动作 + `REJECT: ...` |
| `/balance_car/bridge_state`（**发布**，latched） | `std_msgs/String` | 控制权状态：`control=readonly|taken_over reason=... max_sp=...` |

命令通路（命令接口层：默认只读 + 显式接管）：`/cmd_vel`（`geometry_msgs/Twist`）→ 限幅 →
固件 `SP`，但**只有显式接管后**才会写串口。服务（`std_srvs/Trigger`）：
`~takeover`（接管，接管瞬间发一次 `SP 0`）、`~release`（发 `SP 0` 回只读）、
`~stop`（任何状态都发 `ST` + `SP 0` 并置只读；`~estop` 为别名）。
接管后 `~roi_timeout_s`（默认 5 s）无有效 `/cmd_vel` 自动释放；`~cmd_vel_timeout`
（0.5 s）断流立即撤销速度并停心跳。SP 心跳默认 **0.15 s**（固件 `SP_CMD_TIMEOUT_MS=500`）。
**串口重连不抢控制权**：只读重连只发 `?`；已接管重连重发 `SP 0` 并保持接管。
状态发到 `/balance_car/bridge_state`（`std_msgs/String`）。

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
    │   └── command.py                    # cmd_vel→SP + ST 急停 + raw 命令校验（py2.7+py3.6）
    ├── scripts/balance_car_bridge_node.py # rospy 节点（shebang `#!/usr/bin/env python`）
    ├── launch/bridge.launch               # XML launch（launch-arg 覆盖 config/bridge.yaml）
    ├── config/bridge.yaml                 # 默认参数（私有参数 ~port 等）
    ├── tools/replay.py                    # 无车回放；--dry-run 可完全离线
    └── test/                              # pytest：真实日志回归 + 命令映射 + raw 校验矩阵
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

# 有线 UART（Jetson /dev/ttyTHS1 ↔ STM32 USART2）：115200 8N1，默认
roslaunch balance_car_bridge bridge.launch port:=/dev/ttyTHS1 baud:=115200

# 蓝牙 JDY-23 链路是 9600：用蓝牙必须显式 baud:=9600（本包不改固件蓝牙）
roslaunch balance_car_bridge bridge.launch port:=/dev/rfcomm0 baud:=9600
```

> **波特率**：本包默认 **115200 8N1**，对应有线 UART（Jetson `/dev/ttyTHS1` ↔ STM32
> `USART2`）。蓝牙 JDY-23 链路是固件侧的 **9600**：用蓝牙时必须显式 `baud:=9600`，
> **不要**改固件蓝牙波特率。波特率不对时节点会打印“行缓冲超过 8192 B 仍无换行…检查波特率”
> 的警告，而不是解析出乱数据。
而不是解析出乱数据。

### 3.5 参数（`config/bridge.yaml` / launch-arg 可覆盖）

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `~port` | `/dev/ttyUSB0` | 串口设备（排针 UART 用 `/dev/ttyTHS1`） |
| `~baud` | `115200` | 8N1；有线 UART 默认；用蓝牙必须显式 `baud:=9600`（不改固件） |
| `~frame_id` | `base_link` | `/odom.child_frame_id`、`/tf` child、`/imu.header.frame_id` |
| `~odom_frame` | `odom` | `/odom.header.frame_id`、`/tf` parent |
| `~publish_rate` | `20.0` | rospy.Timer 频率，须 ≥ D1+G4=5 Hz |
| `~input_topic` | `""` | 非空 → 回放模式，不开串口 |
| `~reconnect_backoff` | `1.0` | 串口断线重连退避秒 |
| `~cmd_vel_topic` | `/cmd_vel` | 速度命令订阅话题 |
| `~cmd_vel_timeout` | `0.5` | 上游断流：发一次 `SP 0` 并停止心跳（秒） |
| `~cmd_vel_rate` | `10.0` | 命令下发最高频率 Hz（遥测与命令共用 TX，必须节流） |
| `~max_sp` | `8.0` | SP 限幅（count/50ms，+ = 后退）= 14.816 mm/s（面板 ≈14.8） |
| `~max_sp_source` | `auto` | `auto` 用车端 `?` 回显 `MS=`；`config` 只用 `~max_sp`（都不写 MS） |
| `~control_enabled` | `false` | false=启动只读；true=启动即显式接管 |
| `~takeover_service` | `~takeover` | 接管服务名（Trigger） |
| `~release_service` | `~release` | 释放服务名（Trigger） |
| `~stop_service` | `~stop` | 安全停止服务名（Trigger；`~estop` 别名） |
| `~roi_timeout_s` | `5.0` | 接管后无有效 cmd_vel 自动释放（秒） |
| `~sp_heartbeat_s` | `0.15` | SP 心跳周期（0.10~0.20，越界钳位并告警） |
| `~bridge_state_topic` | `/balance_car/bridge_state` | 仲裁状态（`control=readonly|taken_over ...`） |
| `~enable_raw_cmd` | `false` | raw 通道总开关；开启后仍需已接管，且只允许 ? / ! |
| `~raw_cmd_topic` | `/balance_car/raw_cmd` | 参数下发话题（`std_msgs/String`，一行固件命令，见 §5.1） |
| `~reply_topic` | `/balance_car/reply` | 固件回显 / `REJECT` 话题（`std_msgs/String`，一行一条） |
| `~raw_cmd_max_hz` | `10.0` | raw 命令最高下发频率 Hz |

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

# 默认只读：先显式接管，/cmd_vel 才会落串口
rosservice call /balance_car_bridge/takeover
rostopic echo /balance_car/bridge_state       # control=taken_over reason=... max_sp=...
rosservice call /balance_car_bridge/release   # 发 SP 0 回只读
rosservice call /balance_car_bridge/stop      # ST + SP 0，置未接管（安全动作）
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

* **默认只读**：节点启动、串口连上/重连、存活期间都不发运动命令（只发 `?` 查询）。
  只有 `~takeover`（或 `~control_enabled:=true`）之后 `/cmd_vel` 才会落串口。
* `/cmd_vel` 只取 `linear.x`（m/s，+ = 前进）；映射集中在 `command.py`：
  `SP = -linear.x × (1000 / 1.852)` —— **固件接口 `SP>0 = 后退`**，这是全包唯一取反点。
* 限幅：有效 `max_sp`（`auto` 用车端 `?` 回显的 `MS=`，缺省回退 `~max_sp=8`）。
  8 count/50ms = **14.816 mm/s**（面板 ≈14.8）；日志/状态同时显示两种单位。
  **不写车端 `MS`**，也不靠改 K/I/X 补差；不要盲目放大。
* 接管后 SP 心跳 `~sp_heartbeat_s=0.15 s`（固件 SP 超时 500 ms，留裕量）；只在
  “已接管且 cmd_vel 在有效期内”发送。`~cmd_vel_timeout`（0.5 s）断流 → 发一次
  `SP 0` 撤销并停止心跳，**不会用心跳维持旧速度**。
* 释放：`~release` 发一次 `SP 0` 回只读；`~roi_timeout_s`（默认 5 s）无有效 cmd_vel
  自动释放。重连不自动接管：只读重连只发 `?`；已接管重连重发 `SP 0` 并保持接管。
* 安全停止：`rosservice call /balance_car_bridge/stop`（`~estop` 别名）→ 任何状态都
  先 `ST`、再 `SP 0`，并把状态置为未接管。`ST` 是 v0.3+ 固件整词急停；旧固件回
  `ERR:unknown cmd`（warning），`SP 0` 仍生效。`ST` 不是 latch，但重新运动必须先接管。
* `angular.z` 被忽略（固件转向环 T/U=0 关闭），只在日志里按 10 s 节流告警。
* 串口写和串口读在同一后台线程上用一把写锁串行化；写失败只告警并等读线程重连，不阻塞 ROS 回调。

### 5.1 参数下发通道（`~raw_cmd_topic` → 串口 → `~reply_topic`）

演示/调试用：一条话题消息直接发固件**只读查询**（不改固件、不烧录），固件回显原样发到话题上。

| 项 | 内容 |
| --- | --- |
| 开关 | `~enable_raw_cmd` 默认 **false**：通道关闭，消息被忽略（不写串口） |
| 前置 | 即使开启，也必须已接管（`~takeover`）；否则 `REJECT: read-only interface` |
| 输入 | `~raw_cmd_topic`（默认 `/balance_car/raw_cmd`），`std_msgs/String`，`msg.data` 是一行命令，**不含换行** |
| 校验 | `command.validate_raw_command()`：只允许 `?` / `!` |
| 限速 | `~raw_cmd_max_hz`（默认 10 Hz） |
| 下发 | 与 `/cmd_vel` **同一个**串口写口（`_SerialReader.write_line`），格式 `line + "\n"` |
| 回显 | `~reply_topic`（默认 `/balance_car/reply`）：固件回显原样发出；拒绝发 `REJECT: <reason>` |

**放行**：只有只读查询 `?`（`PAR: ...`）与 `!`（诊断信息）。

**拒绝**（固定返回 `REJECT: read-only interface`，不写车端）：
`O`/`P`/`D`/`K`/`X`/`I`/`N`/`M`/`Y` 等 22 项单字母参数、`MS`/`SV`/`EG`、
`SAVE`/`LOAD`/`DEF`、`SP`/`ST`；空行、> 32 字符、控制字符/换行、非 ASCII、
非字母前缀也会被拒绝并给出结构原因。

```bash
# 先接管；raw 通道需 launch 时 enable_raw_cmd:=true
rosservice call /balance_car_bridge/takeover
rostopic pub -1 /balance_car/raw_cmd std_msgs/String "data: '?'"      # 回显 PAR: ... MS=...
rostopic pub -1 /balance_car/raw_cmd std_msgs/String "data: 'O 3.0'"  # REJECT: read-only interface
```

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
python3 -m pytest test/ -v

# 宿主 Python 2.7（只有 Melodic 官方 rospy 的机器；需 python-pytest）
python  -m pytest test/ -v
```

覆盖：

* 黄金帧：真实日志 `static20.log` 前两行（G/D 各一帧）逐字段校验列号/缩放/物理量；
* 真实日志回归：`docs/validation/analysis/20261123-phaseA/*.log` 全部 **899 行/899 帧**
  逐行解析成功、无 NaN、字段在物理合理区间、同文件内固件 `millis()` 不倒退；
* 容错：CRLF、空行、大小写、缺列、非整数、行尾逗号、超长行都返回 `None`；
* 前向兼容：固件以后加列时老列仍按表解析；
* 预留接口：`parse_binary_frame()`（协议 v1：magic+CRC16）签名存在且显式 `NotImplementedError`；
* 单位换算与 `cmd_vel → SP` 符号/限幅/格式化（`SP>0=后退`，前进必须为负）；
* raw 参数通道准入矩阵（`test/test_raw_command.py`）：只剩 `?`/`!` 只读查询放行；
  22 项单字母、`MS/SV/EG`、`SAVE/LOAD/DEF`、`SP/ST` 全部返回固定
  `read-only interface`；空行、> 32 字符、控制字符/换行、非 ASCII、非字母前缀
  也拒绝且原因可读；
* 控制权仲裁（`test/test_arbitration.py`，假串口 + 假时钟）：默认只读零写入、
  未接管 cmd_vel 不落串口、接管后 SP 与心跳 ≤0.2 s、只读/已接管重连、
  release/stop、ROI 自动释放、上游断流撤销、`MS=` 解析且不写 MS、raw 开关；
* 源码 3.6 语法自检：对 protocol/command/arbitration/node/replay/setup 逐个
  `ast.parse(source, feature_version=(3, 6))`（该 API 需 py3.8+，py2/3.6 宿主上自动 skip）。

日志目录不随包安装，可用 `BALANCE_CAR_LOG_DIR=<dir>` 覆盖；目录不存在时相关用例 `skip`。

关于 Python 2.7 的说明（诚实记录）：

* 本机（Windows）**没有 python2 解释器**，宿主机只用 py3 跑同一套 pytest；
  **Jetson 上已实跑 `python2 -m pytest test/ -q`（Python 2.7.17 / pytest 3.3.2）全量通过**
  （2026-11-27，含新增 raw 校验矩阵）。
* 源码另用 **Python 3.6 的 `ast.parse(feature_version=(3,6))`** 做 3.6 语法自检 + 人工排查
  （禁 f-string、类型注解、dataclass、walrus）。

---

## 9. 已知限制

1. **波特率分两条链路**：本包默认 **115200**（有线 UART，Jetson `/dev/ttyTHS1`）；
   蓝牙 JDY-23 链路是固件侧 9600，用蓝牙时必须显式 `baud:=9600`，本包不改固件。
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
8. **停止/急停不是 latch**：`~stop`/`~estop` 发 `ST`+`SP 0` 并置未接管；
   要再动必须重新 `~takeover`。旧固件无 `ST`（回 `ERR:unknown cmd`，节点 warning），
   `SP 0` 仍生效。
9. **回放模式没有串口**：此时 `~takeover` 会被拒绝，`/cmd_vel` 与 raw 均不下发，属预期。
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

* 2026-12-04 **v0.4（命令接口层最小修正：默认只读 + 显式接管）**：
  - 默认只读：启动/串口连上/重连都不发运动命令（旧版连上即 `SP 0` 已移除）。
  - 新增 `~takeover` / `~release` / `~stop`（Trigger）、`~roi_timeout_s=5.0`、
    `~control_enabled=false`；状态发 `/balance_car/bridge_state`。
  - 串口重连不抢控制权：只读重连只发 `?`；已接管重连重发 `SP 0` 并保持接管。
  - SP 心跳 0.5→**0.15 s**（钳 0.10~0.20）；上游断流撤销后心跳停止。
  - 限速单位：`~max_sp_source=auto` 用车端 `?` 回显 `MS=`，日志/状态显示
    `count/50ms = mm/s`；**不写车端 MS**。
  - raw 通道默认禁用；启用后必须已接管且只允许 `?`/`!`；写命令一律
    `REJECT: read-only interface`。
  - 默认波特率改 **115200**（有线 UART）；蓝牙需显式 `baud:=9600`。
  - 新增 `test/test_arbitration.py`（假串口/假时钟）覆盖仲裁、重连、心跳、断流、单位、raw。
* 2026-11-27 **v0.3（参数下发通道，不改固件）**：
  - 新增 `~raw_cmd_topic`（默认 `/balance_car/raw_cmd`，`std_msgs/String`）：一行固件命令
    → `command.validate_raw_command()` 校验 → 按 `~raw_cmd_max_hz`（默认 10 Hz）限速
    → 走与 `/cmd_vel` **相同的**串口写口下发。
  - 新增 `~reply_topic`（默认 `/balance_car/reply`，`std_msgs/String`）：固件每条非 D/G
    回显原样发出；raw 被拒绝/限速/串口不可用时发 `REJECT: <reason>`（演示可见）。
  - `SP`/`ST` 仍只走 `/cmd_vel` / `~estop`，raw 通道显式拒绝；`SAVE` 等整词命令不开放。
  - 新增 `test/test_raw_command.py`（允许/拒绝矩阵）；Jetson py2.7 全量 pytest 通过。
  - 默认参数、无人发消息时行为与旧版一致（订阅存在但空转）。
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
