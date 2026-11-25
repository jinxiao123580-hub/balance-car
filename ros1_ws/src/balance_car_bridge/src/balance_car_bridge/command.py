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
