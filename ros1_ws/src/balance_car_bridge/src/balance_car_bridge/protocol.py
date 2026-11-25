# -*- coding: utf-8 -*-
"""平衡车串口遥测文本协议解析器（阶段 R1：只读遥测 + 无副作用）。

唯一事实来源
------------
`software/firmware/src/panel/telemetry.cpp`（本文件所有列号/缩放都以它为准）：

* L15        ``10.8 编码器 count = 1 mm；1 count/50ms = 20 count/s = 1.852 mm/s；
              ×100 字段单位 0.01、×1000 字段单位 0.001``
* L163-L250  ``sendSlow()`` —— D 帧，1 Hz，74 个数值字段（首字段是 ``millis``）
* L312-L338  ``sendFast()`` —— G 帧，4 Hz，8 个数值字段（首字段是 ``millis``）

线上格式（ASCII 文本行，``\\n`` 结尾，可能带 ``\\r``）::

    D,<74 个整数>      # 慢帧：完整控制链 + 保护/手动/位置点动状态
    G,<8 个整数>       # 快帧：位置/速度/倾角/目标角/输出/手动请求/蓝牙接收字节

R1 不做 CRC 校验（现有协议没有 CRC）；``parse_binary_frame()`` 是给协议 v1
（二进制 + magic + CRC）预留的入口，当前显式抛 ``NotImplementedError``，避免被误用。

设计要点
--------
* ``D_COLUMNS`` / ``G_COLUMNS`` 是**唯一**的“列号 → 名称 → 缩放 → 单位”表：
  R2 改协议、上协议 v1 时只动这里和 ``parse_binary_frame()``，节点/测试不用改列号。
* ``values`` 里的量全部换算成**物理量**（deg、deg/s、Hz、count、count/50ms……），
  原始整数保留在 ``raw`` 里。这样下游不必重复乘 0.01 / 0.001。
* 纯函数：不读文件、不碰串口、不依赖 ROS，可被 pytest 单独回归。
"""

import math
import time

from collections import namedtuple

# Python 2.7 的 str 是字节串，串口解码后拿到的是 unicode —— 两种都要接受。
try:
    _STRING_TYPES = (basestring,)  # noqa: F821  (Python 2.7)
except NameError:
    _STRING_TYPES = (str,)

# ---------------------------------------------------------------------------
# 单位换算基准（telemetry.cpp L15）
# ---------------------------------------------------------------------------
COUNTS_PER_MM = 10.8
"""10.8 编码器 count = 1 mm。"""

MM_S_PER_COUNT_PER_50MS = 1.852
"""1 count/50ms = 1.852 mm/s。"""

# ---------------------------------------------------------------------------
# 单位换算
#
# 先用“解析后的物理量”（count、count/50ms、deg）做换算，再提供“原始字段→SI”的
# 便捷函数。节点用前者（从 ``TelemetryFrame.values`` 直接取），测试两者都覆盖。
# ---------------------------------------------------------------------------
COUNT_TO_M = 1.0 / (COUNTS_PER_MM * 1000.0)
"""编码器 count → 米。"""

COUNT_PER_50MS_TO_M_S = MM_S_PER_COUNT_PER_50MS / 1000.0
"""count/50ms → m/s。"""

# 上层字段（×100 编码的 count）→ 米；用于 nav_msgs/Odometry 的 x。
POSITION_FIELD_TO_M = 1.0 / (100.0 * COUNTS_PER_MM * 1000.0)
"""位置字段（vehiclePosition×100）→ m。示例：1_080_000 字段 = 1 m。"""

# 上层字段（×1000 编码的 count/50ms）→ m/s；用于 twist.linear.x。
SPEED_FIELD_TO_M_S = MM_S_PER_COUNT_PER_50MS / (1000.0 * 1000.0)
"""速度字段（vehicleSpeed×1000）→ m/s。示例：1000 字段 = 0.001852 m/s。"""

SPEED_FIELD_TO_MM_S = MM_S_PER_COUNT_PER_50MS / 1000.0
"""速度字段 → mm/s。示例：1000 字段 = 1.852 mm/s。"""

MAX_LINE_CHARS = 1024
"""单行上限，超过视为噪声（D 帧约 600 字符，留足余量）。"""


class Column(namedtuple("_Column", "index name scale unit")):
    """遥测帧中的一列（不可变 namedtuple，Python 2.7 / 3.6 通用）。

    属性
    ----
    index : 列号，1 起（= 去掉标签后 split 得到的下标 + 1）。与 firmware 注释的“列N”一致。
    name  : 稳定的 snake_case 字段名，``TelemetryFrame.values`` 用它索引。
    scale : 原始整数 × scale = 物理量。
    unit  : 物理量单位字符串（仅文档/自检用，不参与换算）。
    """

    __slots__ = ()


def _col(index, name, scale, unit):
    return Column(index=index, name=name, scale=scale, unit=unit)


# ---------------------------------------------------------------------------
# D 帧（1 Hz，74 列）—— 逐列对应 telemetry.cpp L175-L249 的注释清单
# ---------------------------------------------------------------------------
D_COLUMNS = (
    _col(1, "millis", 1.0, "ms"),
    _col(2, "pitch", 0.01, "deg"),
    _col(3, "gyro_pitch_rate", 0.01, "deg/s"),
    _col(4, "target_balance_angle", 0.01, "deg"),
    _col(5, "balance_p_output", 1.0, "Hz"),
    _col(6, "balance_d_output", 1.0, "Hz"),
    _col(7, "balance_output", 1.0, "Hz"),
    _col(8, "speed_angle_correction", 0.01, "deg"),
    _col(9, "outer_loop_authority", 0.001, "ratio"),
    # 列 10/11：原速度直投通道已删除（SPEC §5），列位保留固定 0
    _col(10, "reserved_direct_output_raw", 1.0, "reserved"),
    _col(11, "reserved_direct_output_limited", 1.0, "reserved"),
    _col(12, "position_speed_target", 0.001, "count/50ms"),
    _col(13, "mixed_balance_output", 1.0, "Hz"),
    _col(14, "limited_balance_output", 1.0, "Hz"),
    _col(15, "final_balance_output", 1.0, "Hz"),
    _col(16, "turn_output", 1.0, "Hz"),
    _col(17, "vehicle_speed", 0.001, "count/50ms"),
    _col(18, "raw_vehicle_speed", 0.001, "count/50ms"),
    _col(19, "reserved_prediction_delta", 1.0, "reserved"),
    _col(20, "telemetry_speed_snapshot", 0.001, "count/50ms"),
    _col(21, "reserved_prediction_speed", 1.0, "reserved"),
    _col(22, "reserved_direct_brake", 1.0, "reserved"),
    _col(23, "vehicle_position", 0.01, "count"),
    _col(24, "position_error", 0.01, "count"),
    _col(25, "encoder1_count", 1.0, "count"),
    _col(26, "encoder2_count", 1.0, "count"),
    _col(27, "motor1_command_hz", 1.0, "Hz"),
    _col(28, "motor2_command_hz", 1.0, "Hz"),
    _col(29, "acc_pitch", 0.01, "deg"),
    _col(30, "kalman_bias", 0.001, "deg/s"),
    _col(31, "gyro_integ_angle", 0.01, "deg"),
    _col(32, "balance_accel_raw_output", 1.0, "Hz"),
    _col(33, "balance_accel_limited_output", 1.0, "Hz"),
    _col(34, "integrated_motor_speed_command", 1.0, "Hz"),
    _col(35, "speed_error", 0.001, "count/50ms"),
    _col(36, "speed_p_contribution", 0.01, "deg"),
    _col(37, "speed_i_contribution", 0.01, "deg"),
    _col(38, "speed_angle_unclamped", 0.01, "deg"),
    _col(39, "speed_angle_limited", 0.01, "deg"),
    _col(40, "balance_accel_effective_limit", 1.0, "Hz"),
    _col(41, "raw_speed_encoder_mode", 1.0, "enum"),
    _col(42, "dynamic_r", 0.001, "ratio"),
    _col(43, "accel_magnitude_error", 0.001, "g"),
    _col(44, "fall_stop_count", 1.0, "count"),
    _col(45, "telem_gyro_abs_max", 0.01, "deg/s"),
    _col(46, "telem_acc_pitch_dev_max", 0.01, "deg"),
    _col(47, "telem_bal_hz_abs_max", 1.0, "Hz"),
    _col(48, "telem_kalman_bias_min", 0.001, "deg/s"),
    _col(49, "telem_kalman_bias_max", 0.001, "deg/s"),
    _col(50, "manual_forward_requested", 0.001, "deg"),
    _col(51, "manual_forward_applied", 0.001, "deg"),
    # 列 52：manualI1000，自学习已移除，固定 0（保持列数不变）
    _col(52, "reserved_manual_i", 1.0, "reserved"),
    _col(53, "manual_turn_requested", 1.0, "Hz"),
    _col(54, "position_hold_suspended", 1.0, "bool"),
    _col(55, "needs_zero_bitmap", 1.0, "bitmap"),
    _col(56, "ms_since_forward_command", 1.0, "ms"),
    _col(57, "manual_control_mode", 1.0, "enum"),
    _col(58, "target_vehicle_position", 0.01, "count"),
    _col(59, "position_jog_active", 1.0, "bool"),
    _col(60, "position_jog_sequence", 1.0, "count"),
    _col(61, "position_jog_reason", 1.0, "enum"),
    _col(62, "encoder_trust_mode", 1.0, "enum"),
    _col(63, "position_jog_speed", 0.001, "count/50ms"),
    _col(64, "position_jog_goal", 0.01, "count"),
    _col(65, "position_jog_reference_speed", 0.001, "count/50ms"),
    _col(66, "position_lean_requested", 0.001, "deg"),
    _col(67, "position_lean_applied", 0.001, "deg"),
    _col(68, "position_jog_arrival_error", 0.01, "count"),
    _col(69, "position_jog_arrival_good_windows", 1.0, "count"),
    _col(70, "position_lean_kp", 1e-6, "deg/count"),
    _col(71, "position_lean_limit", 0.001, "deg"),
    _col(72, "manual_forward_rate", 0.001, "deg/s"),
    _col(73, "manual_forward_phase", 1.0, "enum"),
    _col(74, "manual_forward_normal_authority", 0.001, "ratio"),
)

# ---------------------------------------------------------------------------
# G 帧（4 Hz，8 列）—— 逐列对应 telemetry.cpp L322-L331 的注释清单
# ---------------------------------------------------------------------------
G_COLUMNS = (
    _col(1, "millis", 1.0, "ms"),
    _col(2, "vehicle_position", 0.01, "count"),
    _col(3, "vehicle_speed", 0.001, "count/50ms"),
    _col(4, "pitch", 0.01, "deg"),
    _col(5, "target_balance_angle", 0.01, "deg"),
    _col(6, "final_balance_output", 1.0, "Hz"),
    _col(7, "manual_forward_requested", 0.001, "deg"),
    _col(8, "bt_rx_bytes", 1.0, "B"),
)

COLUMN_TABLES = {"D": D_COLUMNS, "G": G_COLUMNS}
"""帧标签 → 列定义表。新增帧型只往这里加。"""


class TelemetryFrame(namedtuple("_TelemetryFrame", "kind raw values received_at")):
    """一帧解析结果（不可变 namedtuple）。

    kind         : ``"D"``（1 Hz 慢帧）或 ``"G"``（4 Hz 快帧）。
    raw          : 原始整数元组（含 millis；长度 ≥ 对应列数，多余列原样保留）。
    values       : 列名 → 物理量（已乘 scale）的 dict。
    received_at  : 主机侧接收时刻，Unix 秒（``time.time()`` 语义）。
                   固件 ``millis()`` 与主机时间不同源，R1 用它作 ``header.stamp``。
    """

    __slots__ = ()

    @property
    def device_ms(self):
        """固件上电毫秒计数（两种帧的第 1 列）。"""
        return int(self.raw[0])

    @property
    def columns(self):
        return COLUMN_TABLES[self.kind]

    def get(self, name, default=0.0):
        return self.values.get(name, default)

    @property
    def is_fast(self):
        """True=G 帧（4 Hz），False=D 帧（1 Hz）。"""
        return self.kind == "G"


def parse_line(line, received_at=None):
    """解析一行遥测文本；不合法时返回 ``None``（不抛异常，便于串口容错）。

    容忍：CRLF / 行尾空白 / 空行 / 多余列（前向兼容，固件以后加列不会让解析整体失效）。
    拒绝：非 D/G 标签、缺列、非整数字段、超长行、空行。

    参数
    ----
    line        : 一行文本（可带 ``\\r\\n``）。
    received_at : 主机接收时刻（Unix 秒）。``None`` 时用 ``time.time()``。
                  测试传固定值即可得到确定性结果；节点在“收到该行”时取时间，
                  这就是 R1 的 ``header.stamp`` 来源。
    """
    if not isinstance(line, _STRING_TYPES):
        return None
    text = line.strip()
    if not text or len(text) > MAX_LINE_CHARS:
        return None

    tag, sep, payload = text.partition(",")
    if not sep or not payload:
        return None
    tag = tag.strip()
    columns = COLUMN_TABLES.get(tag)
    if columns is None:
        return None

    fields = payload.split(",")
    if len(fields) < len(columns):
        return None
    try:
        raw = tuple(int(field) for field in fields)
    except ValueError:
        return None

    values = {}
    for column in columns:
        values[column.name] = raw[column.index - 1] * column.scale

    return TelemetryFrame(
        kind=tag,
        raw=raw,
        values=values,
        received_at=time.time() if received_at is None else float(received_at),
    )


def parse_lines(lines, received_at=None):
    """逐行解析，产出 ``TelemetryFrame``（跳过不合法行）。

    主要给离线回放/测试用；节点自己按行调用 :func:`parse_line` 以便统计坏行数。
    """
    for line in lines:
        frame = parse_line(line, received_at=received_at)
        if frame is not None:
            yield frame


def parse_binary_frame(frame, received_at=None):
    """协议 v1 预留入口：解析二进制帧（当前 R1 **未实现**）。

    TODO(protocol v1)：与固件同时升级，建议帧结构::

        offset  size  field
        0       2     magic 0xA5 0x5A
        2       1     version (=1)
        3       1     frame_type (0x01=D 慢帧, 0x02=G 快帧)
        4       2     seq (u16 LE, 每帧 +1，用于丢帧统计)
        6       1     payload_len (字节)
        7       N     payload（每列 int32 LE，列序与 COLUMNS 表一致）
        7+N     2     CRC16/MODBUS(整帧除 CRC 外)
        ==============================
        总长 = 7 + N + 2

    返回的 ``TelemetryFrame.values`` 仍按 ``COLUMN_TABLES`` 换算，这样 R2 的控制
    代码不需要区分 ASCII/二进制来源。实现前必须先在固件侧启用 CRC 并做丢帧统计。

    当前行为：显式抛 ``NotImplementedError``——静默返回 ``None`` 会让调用方
    误以为“这帧坏了”而不是“这功能还没做”。
    """
    raise NotImplementedError(
        "parse_binary_frame() 属于协议 v1（二进制 + magic + CRC16），"
        "R1 只实现 ASCII 文本帧；启用前必须先升级固件遥测格式"
    )


# ---------------------------------------------------------------------------
# 字段 → SI 单位（节点发布 Odometry 用；集中在这里，测试可直接覆盖）
# ---------------------------------------------------------------------------
def position_count_to_m(position_count):
    """解析后的位置物理量（count）→ 米。节点用它填 ``/odom.pose.position.x``。"""
    return position_count * COUNT_TO_M


def position_count_to_mm(position_count):
    """解析后的位置物理量（count）→ 毫米。"""
    return position_count / COUNTS_PER_MM


def speed_count_per_50ms_to_m_s(speed):
    """解析后的速度物理量（count/50ms）→ m/s。节点用它填 ``twist.linear.x``。"""
    return speed * COUNT_PER_50MS_TO_M_S


def speed_count_per_50ms_to_mm_s(speed):
    """解析后的速度物理量（count/50ms）→ mm/s。节点用它填 ``/balance_car/state[2]``。"""
    return speed * MM_S_PER_COUNT_PER_50MS


def position_field_to_m(raw_position_field):
    """``vehicle_position`` 原始字段（×100 count）→ 米（测试/离线脚本用）。"""
    return position_count_to_m(raw_position_field * 0.01)


def position_field_to_mm(raw_position_field):
    """``vehicle_position`` 原始字段 → mm（= raw/1080，与 telemetry.cpp L23 注释一致）。"""
    return raw_position_field / (100.0 * COUNTS_PER_MM)


def speed_field_to_m_s(raw_speed_field):
    """``vehicle_speed`` 原始字段（×1000 count/50ms）→ m/s（测试/离线脚本用）。"""
    return speed_count_per_50ms_to_m_s(raw_speed_field * 0.001)


def speed_field_to_mm_s(raw_speed_field):
    """``vehicle_speed`` 原始字段 → mm/s。"""
    return speed_count_per_50ms_to_mm_s(raw_speed_field * 0.001)


def pitch_deg_to_rad(pitch_deg):
    """倾角：deg → rad（ROS REP-103 用弧度）。"""
    return math.radians(pitch_deg)
