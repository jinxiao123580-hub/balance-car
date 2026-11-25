#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""balance_car_bridge —— 平衡车串口遥测 → ROS 1 Melodic 桥节点（R1）。

ROS 版本：ROS 1 Melodic（catkin / rospy），**不是** ROS 2。
解释器：Python 2.7 与 Python 3.6 双兼容（无 f-string / 类型注解 / dataclass / walrus）。
运行时用哪个解释器由 catkin/用户 PATH 决定；``main()`` 启动时会把
``sys.version_info`` 打进日志，验收时先确认它跑在 py2 还是 py3。

数据流
------
::

    [串口后台线程] --整行--> protocol.parse_line() --TelemetryFrame--> Queue
                                                                        |
    [rospy.Timer @ publish_rate] <--------------------------------------+
        |-- /imu                  sensor_msgs/Imu              (G 帧触发)
        |-- /odom                 nav_msgs/Odometry           (G 帧触发)
        |-- /tf (odom->base_link) geometry_msgs/TransformStamped (G 帧触发)
        `-- /balance_car/state    std_msgs/Float32MultiArray  (每个 D/G 帧触发)

命令通路（R1 只加最小闭环）
---------------------------
* ``/cmd_vel``（geometry_msgs/Twist）→ 取 ``linear.x`` → 限幅到 ``~max_sp``
  → 取反成固件 ``SP`` 值 → 串口写 ``SP <v>\\n``。**SP>0=后退**，映射集中在
  :mod:`balance_car_bridge.command`，节点内不手写符号。
* **看门狗**：``~cmd_vel_timeout``（默认 0.5 s）内没收到 cmd_vel → 发一次 ``SP 0``。
  （v0.3 固件自己也有 SP 链路 500ms 超时看护：``speedCmd != 0`` 且 500ms 无新 SP 会清零；
  这里是主机侧的第二层，二者互补。）
* 服务 ``~estop``（std_srvs/Trigger）→ **先发 ``ST``、再发 ``SP 0``（双保险）**。
  ``ST`` 是 v0.3 固件（2026-11-25 commit ``8727178``）的整词急停：``speedCmd=0`` +
  清运动积分 + 两路 STEP 立即停，下一拍直立 PD 重新接管（车原地站住，不断电）。
  **旧固件**对 ``ST`` 只回 ``ERR:unknown cmd``（节点按 warning 记录，无害）并忽略，
  随后的 ``SP 0`` 仍能把速度指令归零——所以新旧固件都安全。
* 所有写串口的操作都走后台线程的同一把写锁；断线时返回失败、不阻塞 ROS 回调。
* 收到固件命令回显（如 ``SP ok 0.000``）不会当成坏帧；``ERR:...`` 回显按 warning
  节流记录（例如旧固件对 ``ST`` 的 ``ERR:unknown cmd``）。

时间戳：固件 ``millis()`` 与主机不同源；``header.stamp`` 用**主机接收时刻**
（``TelemetryFrame.received_at``），固件原始毫秒值放在 ``/balance_car/state[5]``。

无车自测：参数 ``~input_topic`` 非空时不打开串口，改为订阅该话题上的
``std_msgs/String``（每行一条遥测文本），由 ``tools/replay.py`` 按速率灌入录制的
D/G 日志；解析/发布管线与实车完全一致。
"""

import math
import os
import sys
import threading
import time

try:
    import queue  # Python 3
except ImportError:  # Python 2.7
    import Queue as queue

try:
    import serial  # pyserial；回放模式不依赖
except ImportError:
    serial = None

import rospy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger, TriggerResponse
import tf2_ros

# 源码树直接运行时（未 catkin build / 未 source devel）也能 import 到包内模块。
try:
    from balance_car_bridge import protocol, command
except ImportError:
    _PKG_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
    _SRC_DIR = os.path.join(_PKG_ROOT, "src")
    if _SRC_DIR not in sys.path:
        sys.path.insert(0, _SRC_DIR)
    from balance_car_bridge import protocol, command


# ---------------------------------------------------------------------------
# /balance_car/state 的数组布局（Float32MultiArray.data 下标 → 含义）
# ---------------------------------------------------------------------------
STATE_LAYOUT = (
    "pitch_deg",                  # 0  Kalman 倾角，deg
    "target_balance_angle_deg",   # 1  目标平衡角，deg
    "vehicle_speed_mm_s",         # 2  Kalman 融合速度，mm/s
    "final_balance_output_hz",    # 3  最终 STEP 频率，Hz
    "fall_stop_count",            # 4  倒地保护累计触发次数（仅 D 帧；G 帧沿用最近 D 帧值）
    "device_ms",                  # 5  固件 millis() 原始值，ms（与主机时间不同源）
)

# ---------------------------------------------------------------------------
# 协方差初值（“已知量级”占位，不是标定值；只用于让下游滤波能启动）
# 单位：姿态 rad^2、角速度 (rad/s)^2、位置 m^2、速度 (m/s)^2
# ---------------------------------------------------------------------------
IMU_ORIENTATION_COV = (0.05, 0.0, 0.0,
                       0.0, 2.5e-4, 0.0,
                       0.0, 0.0, 0.05)
IMU_ANGULAR_VELOCITY_COV = (0.05, 0.0, 0.0,
                            0.0, 1e-4, 0.0,
                            0.0, 0.0, 0.05)
# 遥测帧里没有加速度计数据，按 ROS 惯例用对角线 -1 表示“无此数据”
IMU_LINEAR_ACCEL_COV = (-1.0, 0.0, 0.0,
                        0.0, -1.0, 0.0,
                        0.0, 0.0, -1.0)

ODOM_POSE_COV = (1e-4, 0.0, 0.0, 0.0, 0.0, 0.0,
                 0.0, 1e6, 0.0, 0.0, 0.0, 0.0,
                 0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
                 0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
                 0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
                 0.0, 0.0, 0.0, 0.0, 0.0, 1e6)
ODOM_TWIST_COV = (1e-4, 0.0, 0.0, 0.0, 0.0, 0.0,
                  0.0, 1e6, 0.0, 0.0, 0.0, 0.0,
                  0.0, 0.0, 1e6, 0.0, 0.0, 0.0,
                  0.0, 0.0, 0.0, 1e6, 0.0, 0.0,
                  0.0, 0.0, 0.0, 0.0, 1e6, 0.0,
                  0.0, 0.0, 0.0, 0.0, 0.0, 1e6)

QUEUE_MAX = 256           # 解析结果排队上限（publish_rate 过低时防内存膨胀）
RX_CHUNK = 256            # 单次串口读字节数
RX_BUF_MAX = 8192         # 行重组缓冲上限，超过视为流已损坏（波特率/接线不对）
SERIAL_TIMEOUT_S = 0.1    # pyserial 读超时：决定线程多快能响应 stop_event
SERIAL_WRITE_TIMEOUT_S = 0.5
STATS_PERIOD_S = 10.0     # 统计日志周期
SP_CHANGE_EPS = 0.05      # SP 变化小于该值( count/50ms) 且未到心跳时间 → 不重复下发
SP_HEARTBEAT_S = 0.5      # 命令心跳：即使值不变，至少每 0.5s 重发一次
WATCHDOG_PERIOD_S = 0.1   # 看门狗检查周期

#: 认为“值得告警”的转向分量阈值（rad/s）；固件当前转向环 T/U=0（关闭）。
YAW_IGNORE_EPS = 0.05


def _monotonic():
    """Python 2.7 没有 time.monotonic，退化为 time.time（只用于节流/超时差值）。"""
    if hasattr(time, "monotonic"):
        return time.monotonic()
    return time.time()


def _is_finite(value):
    """math.isfinite 是 3.2+ 才有的；py2.7 用 isnan/isinf 组合。"""
    return not (math.isnan(value) or math.isinf(value))


class _SerialReader(threading.Thread):
    """后台串口线程：打开 → 按字节读 → 按 ``\\n`` 切行 → 回调；并暴露线程安全的写口。

    断连（打开失败 / 读异常）不退出线程，按 ``backoff_s`` 退避重连；只有
    ``stop_event`` 置位才结束。USB 转串口热插拔、设备晚插、权限临时不可用都能自愈。
    """

    def __init__(self, node, port, baud, backoff_s):
        super(_SerialReader, self).__init__(name="balance_car_serial")
        self.daemon = True  # Python 2.7 的 Thread 不接受 daemon= 参数，这里赋值
        self._node = node
        self._port = port
        self._baud = baud
        self._backoff_s = backoff_s
        self._stop_event = node.stop_event
        self._ser = None
        self._write_lock = threading.Lock()

    # -- 对外：命令写口（node 的 cmd_vel / watchdog / estop 调到这里） --------
    def write_line(self, text):
        """把一行命令写进串口；成功 True，串口未连/写失败 False（不抛异常）。"""
        if serial is None:
            return False
        payload = text.encode("ascii", "ignore")
        with self._write_lock:
            ser = self._ser
            if ser is None:
                return False
            try:
                ser.write(payload)
                return True
            except (serial.SerialException, OSError, ValueError) as exc:
                self._node.log_throttled(
                    "warn",
                    "串口写失败（命令未下发）：{0}；等待读线程重连".format(exc),
                    key="serial-write",
                )
                return False

    # -- 线程主体 -----------------------------------------------------------
    def run(self):
        buf = bytearray()
        while not self._stop_event.is_set():
            if self._ser is None:
                try:
                    self._ser = serial.Serial(
                        port=self._port,
                        baudrate=self._baud,
                        bytesize=serial.EIGHTBITS,
                        parity=serial.PARITY_NONE,
                        stopbits=serial.STOPBITS_ONE,
                        timeout=SERIAL_TIMEOUT_S,
                        write_timeout=SERIAL_WRITE_TIMEOUT_S,
                    )
                except (serial.SerialException, OSError, ValueError) as exc:
                    self._node.log_throttled(
                        "warn",
                        "串口打开失败 port={0} baud={1}: {2}；{3:.1f}s 后重试".format(
                            self._port, self._baud, exc, self._backoff_s),
                        key="serial-open",
                    )
                    self._stop_event.wait(self._backoff_s)
                    continue
                buf = bytearray()
                self._node.on_serial_connected()

            try:
                chunk = self._ser.read(RX_CHUNK)
            except (serial.SerialException, OSError) as exc:
                self._node.log_throttled(
                    "warn",
                    "串口读失败（设备掉线？）：{0}；关闭并 {1:.1f}s 后重连".format(
                        exc, self._backoff_s),
                    key="serial-read",
                )
                self._close()
                self._stop_event.wait(self._backoff_s)
                continue

            if not chunk:
                continue  # 读超时，无数据

            # py2 的 bytearray.extend 不接受 str（pyserial 在 py2 返回 str），先转 bytearray
            buf.extend(bytearray(chunk))
            if len(buf) > RX_BUF_MAX:
                # 长时间收不到换行说明波特率/接线不对：丢掉半行重新同步
                del buf[:]
                self._node.log_throttled(
                    "warn",
                    "串口行缓冲超过 {0} B 仍无换行，已丢弃；检查波特率（当前 {1}）与接线".format(
                        RX_BUF_MAX, self._baud),
                    key="serial-overflow",
                )
                continue

            while True:
                newline = buf.find(b"\n")
                if newline < 0:
                    break
                raw_line = bytes(buf[:newline])
                del buf[:newline + 1]
                # 固件用 \n 结尾；若带 \r 由 protocol.parse_line 的 strip 处理
                self._node.handle_line(raw_line.decode("ascii", "ignore"))

        self._close()

    def _close(self):
        with self._write_lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None


class BalanceCarBridgeNode(object):
    """ROS 1 串口桥节点：遥测发布 + 最小速度命令通路。"""

    def __init__(self):
        # ---- 参数（全部是私有参数 ~name，launch/yaml 可覆盖） --------------
        self.port = str(rospy.get_param("~port", "/dev/ttyUSB0"))
        self.baud = int(rospy.get_param("~baud", 9600))
        self.frame_id = str(rospy.get_param("~frame_id", "base_link"))
        self.odom_frame = str(rospy.get_param("~odom_frame", "odom"))
        self.publish_rate = float(rospy.get_param("~publish_rate", 20.0))
        if self.publish_rate <= 0.0:
            rospy.logwarn("publish_rate={0} 非法，回退到 20.0 Hz".format(self.publish_rate))
            self.publish_rate = 20.0
        self.input_topic = str(rospy.get_param("~input_topic", ""))
        self.reconnect_backoff = max(0.05, float(rospy.get_param("~reconnect_backoff", 1.0)))
        self.cmd_vel_topic = str(rospy.get_param("~cmd_vel_topic", "/cmd_vel"))
        self.cmd_vel_timeout = max(0.05, float(rospy.get_param("~cmd_vel_timeout", 0.5)))
        self.cmd_vel_rate = max(1.0, float(rospy.get_param("~cmd_vel_rate", 10.0)))
        self.max_sp = abs(float(rospy.get_param("~max_sp", 8.0)))
        if self.max_sp <= 0.0:
            rospy.logwarn("max_sp={0} 非法，回退到 8.0 count/50ms".format(self.max_sp))
            self.max_sp = 8.0

        # ---- 内部状态 -----------------------------------------------------
        self.stop_event = threading.Event()
        self._frames = queue.Queue(maxsize=QUEUE_MAX)
        self._reader = None
        self._gyro_pitch_rate_rad_s = 0.0   # 最近一次 D 帧角速度（G 帧发布 /imu 时复用）
        self._fall_stop_count = 0           # 最近一次 D 帧倒地保护计数
        self._log_times = {}
        self._stats = {"lines": 0, "d": 0, "g": 0, "bad": 0, "dropped": 0,
                       "echo": 0, "echo_err": 0}
        self._stats_last = _monotonic()
        self._last_cmd_vel_time = _monotonic()
        self._last_sp = None
        self._last_sp_send = 0.0
        self._zero_sp_sent = False
        self._shutdown_done = False

        # ---- 发布者 / TF --------------------------------------------------
        self.pub_imu = rospy.Publisher("imu", Imu, queue_size=10)
        self.pub_odom = rospy.Publisher("odom", Odometry, queue_size=10)
        self.pub_state = rospy.Publisher("balance_car/state", Float32MultiArray, queue_size=10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()

        # ---- 输入源：串口线程 或 回放话题 --------------------------------
        if self.input_topic:
            rospy.Subscriber(self.input_topic, String, self._on_replay_msg, queue_size=100)
            rospy.loginfo("回放模式：不打开串口，订阅 %s（每行一条遥测文本）", self.input_topic)
        else:
            if serial is None:
                raise RuntimeError(
                    "未安装 pyserial：实车串口模式需要 python-serial / python3-serial")
            self._reader = _SerialReader(self, self.port, self.baud, self.reconnect_backoff)
            self._reader.start()
            rospy.loginfo("串口模式：%s @ %d 8N1（遥测只读 + SP 命令，断线自动重连）",
                          self.port, self.baud)

        # ---- 命令通路 -----------------------------------------------------
        rospy.Subscriber(self.cmd_vel_topic, Twist, self._on_cmd_vel, queue_size=10)
        self.estop_service = rospy.Service("~estop", Trigger, self._handle_estop)

        # ---- 定时器 -------------------------------------------------------
        rospy.Timer(rospy.Duration(1.0 / self.publish_rate), self._publish_tick)
        rospy.Timer(rospy.Duration(WATCHDOG_PERIOD_S), self._watchdog)

        rospy.loginfo(
            "balance_car_bridge 就绪：publish_rate=%.1f Hz frame_id=%s odom_frame=%s "
            "cmd_vel=%s max_sp=%.2f cmd_vel_timeout=%.2fs", self.publish_rate,
            self.frame_id, self.odom_frame, self.cmd_vel_topic, self.max_sp,
            self.cmd_vel_timeout)

    # ------------------------------------------------------------------
    # 输入
    # ------------------------------------------------------------------
    def handle_line(self, text):
        """收到一行原始文本（串口线程 / 回放订阅都走这里）。"""
        self._stats["lines"] += 1
        stripped = text.strip()
        if not stripped:
            return
        prefix = stripped.split(",", 1)[0].strip()
        if prefix not in ("D", "G"):
            # 固件命令回显（"SP ok ..."、"MOTION OK"、旧固件的 "ERR:unknown cmd" 等）
            self._stats["echo"] += 1
            if stripped.upper().startswith("ERR"):
                # 固件拒绝命令：按 warning 记录（不是节点错误，也不是遥测坏帧）。
                # 典型场景：旧固件（< v0.3）不支持 ST，回 "ERR:unknown cmd"；~estop 随后仍发 SP 0。
                self._stats["echo_err"] += 1
                self.log_throttled(
                    "warn",
                    "固件命令回显错误（累计 {0} 条；旧固件对 ST 会回 ERR:unknown cmd，"
                    "属预期、随后的 SP 0 仍生效）: {1!r}".format(
                        self._stats["echo_err"], stripped[:100]),
                    key="fw-echo-err",
                    period=10.0,
                )
            elif len(stripped) <= 120:
                rospy.logdebug("忽略非遥测行: %r", stripped)
            return
        frame = protocol.parse_line(stripped, received_at=time.time())
        if frame is None:
            self._stats["bad"] += 1
            self.log_throttled(
                "warn",
                "丢弃无法解析的遥测行（累计 {0} 行）：{1!r}".format(
                    self._stats["bad"], stripped[:80]),
                key="bad-line",
                period=10.0,
            )
            return
        try:
            self._frames.put_nowait(frame)
        except queue.Full:
            self._stats["dropped"] += 1
            try:
                self._frames.get_nowait()  # 丢最旧，保最新
                self._frames.put_nowait(frame)
            except queue.Empty:
                pass
            self.log_throttled(
                "warn",
                "解析队列已满，丢弃最旧帧（累计 {0} 帧）；检查 publish_rate 是否过低".format(
                    self._stats["dropped"]),
                key="queue-full",
                period=10.0,
            )

    def _on_replay_msg(self, msg):
        self.handle_line(msg.data)

    def on_serial_connected(self):
        """串口（重新）连上：把速度指令归零，保证上车后不会残留旧 ``SP``。"""
        rospy.loginfo("串口已连接：%s @ %d 8N1", self.port, self.baud)
        self._last_cmd_vel_time = _monotonic()
        self._zero_sp_sent = self._send_sp(0.0)

    # ------------------------------------------------------------------
    # 发布（rospy.Timer 线程；rospy.Publisher 线程安全）
    # ------------------------------------------------------------------
    def _publish_tick(self, event=None):
        latest = None
        latest_fast = None
        latest_slow = None
        while True:
            try:
                frame = self._frames.get_nowait()
            except queue.Empty:
                break
            latest = frame
            if frame.is_fast:
                latest_fast = frame
                self._stats["g"] += 1
            else:
                latest_slow = frame
                self._stats["d"] += 1

        if latest is None:
            self._maybe_log_stats()
            return

        if latest_slow is not None:
            self._gyro_pitch_rate_rad_s = protocol.pitch_deg_to_rad(
                latest_slow.get("gyro_pitch_rate"))
            self._fall_stop_count = int(round(latest_slow.get("fall_stop_count")))

        # 运动类话题以 G 帧（4 Hz）为触发；只有 D 帧时只发 /balance_car/state。
        if latest_fast is not None:
            self._publish_motion(latest_fast)
        self._publish_state(latest)
        self._maybe_log_stats()

    def _publish_motion(self, frame):
        stamp = rospy.Time.from_sec(frame.received_at)
        x_m = protocol.position_count_to_m(frame.get("vehicle_position"))
        v_m_s = protocol.speed_count_per_50ms_to_m_s(frame.get("vehicle_speed"))
        pitch_rad = protocol.pitch_deg_to_rad(frame.get("pitch"))

        # ---- /imu ---------------------------------------------------------
        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = self.frame_id
        half = 0.5 * pitch_rad
        imu.orientation.x = 0.0
        imu.orientation.y = math.sin(half)
        imu.orientation.z = 0.0
        imu.orientation.w = math.cos(half)
        imu.orientation_covariance = list(IMU_ORIENTATION_COV)
        imu.angular_velocity.x = 0.0
        imu.angular_velocity.y = self._gyro_pitch_rate_rad_s
        imu.angular_velocity.z = 0.0
        imu.angular_velocity_covariance = list(IMU_ANGULAR_VELOCITY_COV)
        imu.linear_acceleration_covariance = list(IMU_LINEAR_ACCEL_COV)
        self.pub_imu.publish(imu)

        # ---- /odom --------------------------------------------------------
        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.frame_id
        odom.pose.pose.position.x = x_m
        odom.pose.pose.position.y = 0.0
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.w = 1.0  # 无偏航测量 → yaw 恒 0（见 README 已知限制）
        odom.pose.covariance = list(ODOM_POSE_COV)
        odom.twist.twist.linear.x = v_m_s
        odom.twist.covariance = list(ODOM_TWIST_COV)
        self.pub_odom.publish(odom)

        # ---- /tf: odom -> base_link --------------------------------------
        tf_msg = TransformStamped()
        tf_msg.header.stamp = stamp
        tf_msg.header.frame_id = self.odom_frame
        tf_msg.child_frame_id = self.frame_id
        tf_msg.transform.translation.x = x_m
        tf_msg.transform.translation.y = 0.0
        tf_msg.transform.translation.z = 0.0
        tf_msg.transform.rotation.w = 1.0
        self.tf_broadcaster.sendTransform(tf_msg)

    def _publish_state(self, frame):
        data = [
            float(frame.get("pitch")),
            float(frame.get("target_balance_angle")),
            float(protocol.speed_count_per_50ms_to_mm_s(frame.get("vehicle_speed"))),
            float(frame.get("final_balance_output")),
            float(self._fall_stop_count),
            float(frame.device_ms),
        ]
        msg = Float32MultiArray()
        msg.data = data
        self.pub_state.publish(msg)

    # ------------------------------------------------------------------
    # 命令通路：/cmd_vel → SP，看门狗，急停
    # ------------------------------------------------------------------
    def _on_cmd_vel(self, msg):
        self._last_cmd_vel_time = _monotonic()
        linear_x = float(msg.linear.x)
        if not _is_finite(linear_x):
            self.log_throttled("warn", "cmd_vel.linear.x 非有限值，忽略", key="bad-cmd-vel")
            return
        if abs(float(msg.angular.z)) > YAW_IGNORE_EPS:
            self.log_throttled(
                "warn",
                "收到 cmd_vel.angular.z={0:.3f}，但固件转向环当前关闭（T/U=0），已忽略".format(
                    float(msg.angular.z)),
                key="yaw-ignored",
                period=10.0,
            )
        sp = command.clamp_to_sp(linear_x, self.max_sp)
        now = _monotonic()
        # 命令节流：值几乎不变且未到心跳时间 → 不重复写串口（避免 9600 波特被命令挤占）
        if (self._last_sp is not None
                and abs(sp - self._last_sp) < SP_CHANGE_EPS
                and (now - self._last_sp_send) < SP_HEARTBEAT_S):
            return
        if (now - self._last_sp_send) < (1.0 / self.cmd_vel_rate) and self._last_sp is not None:
            return  # 最高下发频率限制
        self._send_sp(sp)

    def _watchdog(self, event=None):
        if self._reader is None:
            return
        if self._zero_sp_sent:
            return
        if (_monotonic() - self._last_cmd_vel_time) < self.cmd_vel_timeout:
            return
        rospy.logwarn("cmd_vel 超时 %.2fs，发送 SP 0（速度指令归零）", self.cmd_vel_timeout)
        self._zero_sp_sent = self._send_sp(0.0)

    def _send_sp(self, sp):
        """把 SP 值写到串口；成功 True。sp 单位 count/50ms（+ = 后退）。"""
        line = command.format_sp_command(sp)
        self._last_sp = float(sp)
        self._last_sp_send = _monotonic()
        if self._reader is None:
            self.log_throttled(
                "warn",
                "当前无串口（回放模式？），命令未下发：{0!r}".format(line.strip()),
                key="no-serial-cmd",
                period=10.0,
            )
            return False
        ok = self._reader.write_line(line)
        if ok:
            rospy.logdebug("下发命令 %r", line.strip())
        return ok

    def _handle_estop(self, req):
        """``~estop``：先 ST（v0.3+ 完整急停），再 SP 0（旧固件回退），双保险。"""
        st_line, sp_line = command.format_estop_commands()
        ok_st = False
        if self._reader is not None:
            ok_st = self._reader.write_line(st_line)
        ok_sp = self._send_sp(0.0)
        self._zero_sp_sent = ok_sp
        if ok_st or ok_sp:
            rospy.logwarn(
                "~estop 触发：ST(sent=%s) + SP 0(sent=%s)。ST 为 v0.3+ 固件整词急停；"
                "旧固件会回 ERR:unknown cmd（warning，回退由 SP 0 完成）。", ok_st, ok_sp)
            return TriggerResponse(
                success=True,
                message="ST sent={0}, SP 0 sent={1}".format(ok_st, ok_sp))
        rospy.logerr("~estop 触发但串口不可用：ST / SP 0 均未下发！")
        return TriggerResponse(success=False, message="serial not available; ST/SP 0 not sent")

    # ------------------------------------------------------------------
    # 工具
    # ------------------------------------------------------------------
    def log_throttled(self, level, message, key, period=5.0):
        """按 key 节流的日志（串口反复掉线/坏行时避免刷屏）。"""
        now = _monotonic()
        last = self._log_times.get(key)
        if last is not None and (now - last) < period:
            return
        self._log_times[key] = now
        if level == "warn":
            rospy.logwarn(message)
        elif level == "error":
            rospy.logerr(message)
        elif level == "debug":
            rospy.logdebug(message)
        else:
            rospy.loginfo(message)

    def _maybe_log_stats(self):
        now = _monotonic()
        if now - self._stats_last < STATS_PERIOD_S:
            return
        self._stats_last = now
        rospy.loginfo(
            "统计：行 %d / D %d / G %d / 坏行 %d / 队列丢弃 %d / 非遥测回显 %d（其中 ERR %d）",
            self._stats["lines"], self._stats["d"], self._stats["g"],
            self._stats["bad"], self._stats["dropped"], self._stats["echo"],
            self._stats["echo_err"])

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------
    def shutdown(self):
        if self._shutdown_done:
            return
        self._shutdown_done = True
        if self._reader is not None:
            try:
                self._reader.write_line(command.format_sp_command(0.0))
                rospy.loginfo("退出前已下发 SP 0")
            except Exception:
                pass
            self.stop_event.set()
            self._reader.join(timeout=2.0)
            self._reader = None


def main():
    rospy.init_node("balance_car_bridge", anonymous=False)
    # 验收时先确认跑在哪个解释器：Melodic 官方二进制是 py2.7，源码 py3 构建则是 3.6
    rospy.loginfo("balance_car_bridge 启动：Python %s（可执行文件 %s）",
                  sys.version.replace("\n", " "), sys.executable)
    node = None
    try:
        node = BalanceCarBridgeNode()
        rospy.on_shutdown(node.shutdown)
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
    finally:
        if node is not None:
            node.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
