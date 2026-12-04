# -*- coding: utf-8 -*-
"""cmd_vel → 固件 ``SP`` 命令的纯函数映射（无 ROS 依赖，Python 2.7 / 3.6 通用）。

固件事实（唯一来源：``software/firmware/src/panel/cmd.cpp``）：

* ``SP <v>``  —— 目标速度，单位 **count/50ms**，固件钳位到
  ``±MAX_TARGET_FORWARD_SPEED``（默认 30，可用 ``MS`` 命令在 [0.5, 60] 内改）；
* **接口约定：``SP>0 = 后退``，``SP<0 = 前进``**（cmd.cpp L25、L63-L66 附近的
  “2026-11-23 极性修正：接口语义不变，内部 speedCmd 取反”）；
* ``SP`` 是唯一的速度设定入口，与 ``^`` 手动倾角通路互斥；
* 固件另有 **SP 链路 500ms 超时看护**（``control/cascade.cpp``，``SP_CMD_TIMEOUT_MS=500``）：
  ``speedCmd != 0`` 且 500 ms 没有新 ``SP`` → 固件自己清零（``clearMotionIntegrator()``）；
  ROS 侧的 cmd_vel 看门狗是**第二层**，两者互补。
* ``ST`` 急停：**v0.3 固件起支持**（2026-11-25 合并的 commit ``8727178``；整词、无参数、
  不闩锁）。语义 = ``speedCmd=0`` + ``clearMotionIntegrator()`` + ``stopBothMotors()``，
  下一拍直立 PD 重新接管，所以车会“原地站住”而不是断电倒下。
  **旧固件**（< v0.3）对 ``ST`` 回 ``ERR:unknown cmd`` 并忽略它。因此 ROS 侧 ``~estop``
  采用**双保险**：先发 ``ST``，再发 ``SP 0``（旧固件靠 ``SP 0`` 仍能把速度指令归零）。

换算依据（telemetry.cpp L15 / cmd.h 第四节）：

    10.8 编码器 count = 1 mm；1 count/50ms = 1.852 mm/s = 0.001852 m/s
    => SP[count/50ms] = -linear_x[m/s] × (1000 / 1.852)

为什么取负号：ROS ``cmd_vel.linear.x > 0`` 约定为**前进**，而固件 ``SP > 0`` 是**后退**，
两者反向。这个唯一的取反点集中在本模块，节点里不再手写符号。

安全边界（节点侧还会再钳一次；固件侧也会钳，三层不冲突）：

* ``max_sp`` 默认 8 count/50ms ≈ 14.8 mm/s。SP=8 是固件实测的临界起步档
  （|K|=0.10 时速度环角修正刚好不饱和，见 cmd.cpp 注释）；不要盲目放大。
* 固件默认 ``MAX_TARGET_FORWARD_SPEED=30``；即便节点发送更大的值也会被固件钳住，
  但 R1 不依赖这一点，节点自己的 ``max_sp`` 才是第一道限幅。
"""

from balance_car_bridge import protocol

#: 1 m/s 对应的 SP 值（count/50ms）。≈ 539.9568
SP_PER_M_S = 1.0 / (protocol.MM_S_PER_COUNT_PER_50MS / 1000.0)

#: 固件 SP 接口方向：+1 表示“SP 正 = 前进”。本固件实测约定是 -1（SP>0=后退）。
CMDV_TO_SP_SIGN = -1.0

#: 单条 SP 命令的线上格式；固件用 strtof 解析、行尾必须是 '\n' 或 '\r'（cmd.h §五）。
SP_COMMAND_FORMAT = "SP {:.3f}\n"

#: 急停整词命令（v0.3 固件起支持；旧固件回 ``ERR:unknown cmd``，无害）。
ST_COMMAND = "ST\n"

#: 认为“命令已归零”的阈值（count/50ms）。
SP_ZERO_EPS = 1.0e-9


def clamp(value, low, high):
    """把 value 钳到 [low, high]（low 应 <= high）。"""
    if value < low:
        return low
    if value > high:
        return high
    return value


def cmd_vel_to_sp(linear_x_m_s):
    """ROS 前进速度（m/s）→ 固件 SP 接口值（count/50ms，+ = 后退），**不含限幅**。"""
    value = CMDV_TO_SP_SIGN * float(linear_x_m_s) * SP_PER_M_S
    # 归一化 -0.0：否则会写出 "SP -0.000"（固件能解析，但看着像 bug）
    if abs(value) < SP_ZERO_EPS:
        return 0.0
    return value


def clamp_to_sp(linear_x_m_s, max_sp):
    """ROS 前进速度 → 钳位后的 SP 值；``max_sp`` 为正数（count/50ms）。"""
    return clamp(cmd_vel_to_sp(linear_x_m_s), -abs(float(max_sp)), abs(float(max_sp)))


def format_sp_command(sp):
    """SP 值 → 一行串口命令（含行尾 ``\\n``）；零值统一输出 ``SP 0.000``。"""
    value = float(sp)
    if abs(value) < SP_ZERO_EPS:
        value = 0.0
    return SP_COMMAND_FORMAT.format(value)


def format_estop_commands():
    """``~estop`` 的双保险命令序列：先 ``ST``（v0.3+ 完整急停），再 ``SP 0``（旧固件回退）。

    返回 ``(ST 行, SP 0 行)``，调用方按顺序写串口。旧固件对 ``ST`` 只会回
    ``ERR:unknown cmd``（节点按 warning 记录，不中断），随后的 ``SP 0`` 仍生效。
    """
    return (ST_COMMAND, format_sp_command(0.0))


def sp_command_for_linear_x(linear_x_m_s, max_sp):
    """便捷组合：cmd_vel → 限幅 → 可直接写入串口的一行命令。"""
    return format_sp_command(clamp_to_sp(linear_x_m_s, max_sp))


def is_sp_zero(sp):
    """是否等价于“停车”档。"""
    return abs(float(sp)) < SP_ZERO_EPS


# ---------------------------------------------------------------------------
# raw 命令通道：/balance_car/raw_cmd（std_msgs/String）的准入校验
# ---------------------------------------------------------------------------
# 安全策略（命令接口层最小修正，2026-12）：
#
# * raw 通道**默认禁用**（节点参数 ``~enable_raw_cmd=false``）；
# * 即使启用，也必须处于**已接管**状态才受理
#   （``arbitration.ControlArbiter.check_raw`` 先查状态再调本函数）；
# * 只允许只读查询：``?``（固件回 ``PAR: ...`` 参数行）与 ``!``（诊断信息）；
# * 一切会改车端状态的命令——单字母 22 项 ``P D O …``、两字母 ``MS``/``SV``/``EG``、
#   整词 ``SAVE``/``LOAD``/``DEF``，以及 ``SP``/``ST``——**一律拒绝**，
#   原因固定为 ``read-only interface``，节点广播 ``REJECT: read-only interface``。
#   （``SP`` 仍由 ``/cmd_vel`` 专用通路负责，``ST`` 由 ``~estop``/``~stop`` 负责。）
#
# 事实来源：``software/firmware/src/panel/cmd.h`` 文件头「解析优先级」——
# 单字母 22 项、两字母 MS/SV/EG、整词 SAVE/LOAD/DEF 都会改 RAM 参数或触发
# flash 存取，不属于只读接口。

#: 所有写命令被拒时的固定原因（节点前缀 ``REJECT: `` 后广播）。
READ_ONLY_REJECT_REASON = "read-only interface"

#: 只读查询白名单：``?`` = 参数回显（PAR: ...），``!`` = 诊断信息。
RAW_QUERY_COMMANDS = ("?", "!")

#: raw 单行命令的最大长度（字符）。固件行缓冲 48 B、单次最多读 32 B（cmd.h §五），
#: 这里压在 32 B 以内，超长一律在主机侧拒绝，不把垃圾灌进串口链路。
RAW_COMMAND_MAX_LEN = 32

try:  # Python 2.7：msg.data 可能是 str 或 unicode；Python 3 只有 str
    _STRING_TYPES = (basestring,)  # noqa: F821  (py2 内建)
except NameError:  # pragma: no cover - py3 分支
    _STRING_TYPES = (str,)


def validate_raw_command(line):
    """校验一行手工下发的固件命令，返回 ``(ok, reason)``。

    这是 ``~raw_cmd_topic``（默认 ``/balance_car/raw_cmd``）的**语法/语义**校验；
    “通道是否启用、是否已接管”由 :class:`arbitration.ControlArbiter` 先行判断。
    ``ok=True`` 才允许把 ``line + "\\n"`` 交给串口写口；``ok=False`` 时节点以
    ``REJECT: <reason>`` 广播到 ``~reply_topic``。

    纯函数、无 ROS 依赖、py2.7/py3.6 通用，可单测。**只允许只读查询**：

    * ``?`` —— 参数回显（``PAR: ... MS=...``）；
    * ``!`` —— 诊断信息。

    其余一律拒绝（``read-only interface``）：单字母参数 ``O 3.0`` / ``P 600`` /
    ``X 0.02``，两字母 ``MS 30`` / ``SV 0.1`` / ``EG 0.05``，整词 ``SAVE`` /
    ``LOAD`` / ``DEF``，速度命令 ``SP 5``，急停 ``ST``。结构性问题（None、非字符串、
    换行、控制字符、非 ASCII、超长、空行、非字母前缀）单独给出原因。

    大小写与首尾空格宽容（固件 ``handleLine`` 允许前导空格与大小写混用，cmd.h §五）。

    :param line: 一行原始命令（不含行尾换行；带换行会被拒绝）
    :returns: ``(ok, reason)``；``ok=True`` 时 ``reason`` 为 ``""``
    """
    if line is None:
        return False, "命令为空（msg.data 是 None）"
    if not isinstance(line, _STRING_TYPES):
        return False, "命令类型非法（需要字符串，实际 {0}）".format(type(line).__name__)
    if "\n" in line or "\r" in line:
        return False, "含换行符（msg.data 必须是单行命令，不要带 \\n）"
    for char in line:
        code = ord(char)
        if code < 0x20 or code == 0x7F:
            return False, "含控制字符（0x{0:02X}），只允许可见 ASCII".format(code)
        if code > 0x7E:
            return False, "含非 ASCII 字符，固件只接受 ASCII 命令"

    body = line.strip()
    if not body:
        return False, "命令为空（空白行）"
    if len(body) > RAW_COMMAND_MAX_LEN:
        return False, "命令过长（{0} > {1} 字符）".format(len(body), RAW_COMMAND_MAX_LEN)
    if body in RAW_QUERY_COMMANDS:
        return True, ""

    parts = body.split()
    head = parts[0]
    if head.isalpha():
        # 写参数 / flash 存取 / SP / ST 全部走这里——接口层只读，没有例外。
        return False, READ_ONLY_REJECT_REASON
    return False, "非法前缀 {0!r}（只读接口只允许 ? 或 !）".format(head)
