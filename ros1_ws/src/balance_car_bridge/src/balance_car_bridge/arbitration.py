# -*- coding: utf-8 -*-
"""控制权仲裁 + 命令安全层（纯 Python，无 ROS / 无 pyserial 依赖）。

为什么单独一层
--------------
节点启动、串口连上/重连、仅仅活着，都**不允许**默认发运动命令；只有显式接管
（``~takeover`` 服务或启动参数 ``~control_enabled:=true``）后才允许 ``/cmd_vel``
落到串口。把“谁能写运动命令”做成代码级状态机，而不是调用方约定，才能被单测
固定住（``test/test_arbitration.py`` 注入假串口 + 假时钟直接验证写口调用集合）。

状态机
------
::

    READONLY --takeover()----------------> TAKEN_OVER
       ^                                      |
       |                                      |-- release() / ROI 超时
       +--------------------------------------+
       |                                      |
       +---- stop()（任何状态，安全越权）<-----+

* ``READONLY``：除 ``?`` / ``!`` 只读查询与 ``stop()`` 安全动作外，**零运动写入**。
* ``TAKEN_OVER``：``/cmd_vel`` → ``SP``；``SP`` 心跳（默认 0.15 s，固件
  ``SP_CMD_TIMEOUT_MS=500``，留 350 ms 裕量）；``/cmd_vel`` 断流立即撤销。
* 串口重连：``READONLY`` 下只发 ``?``；``TAKEN_OVER`` 下重发一次 ``SP 0`` 并保持
  接管（车端可能已复位），日志写明“重连后重新归零”。
* ROI（``~roi_timeout_s``，默认 5 s）：接管后这么久没有有效 ``/cmd_vel`` →
  自动释放回 ``READONLY``（防止接管后操作者消失）。
* 上游断流（``~cmd_vel_timeout``，默认 0.5 s）：发一次 ``SP 0`` 撤销速度，
  心跳随之停止（**不会**用心跳掩盖上游断流）；ROI 到期再回只读。

限速单位
--------
``max_sp`` 的单位是固件接口的 **count/50ms**；``1 count/50ms = 1.852 mm/s``。
默认 ``~max_sp_source=auto``：串口连上后发一次 ``?``，解析 ``PAR: ... MS=...``
并以车端 ``MS`` 为有效上限；解析不到才回退 ``~max_sp``。**绝不**给车端写 ``MS``。

所有写口都走注入的 ``link.write_line(text)``；本模块不认识串口对象，测试注入
假 link 即可断言“写了哪些行、什么时候写的”。
"""

import re
import time

from balance_car_bridge import command, protocol

# ---------------------------------------------------------------------------
# 状态 / 参数常量
# ---------------------------------------------------------------------------
STATE_READONLY = "readonly"
STATE_TAKEN_OVER = "taken_over"

DEFAULT_HEARTBEAT_S = 0.15
"""SP 心跳周期默认值，s。固件 SP 超时 500 ms，0.15 s 留 350 ms 裕量。"""

HEARTBEAT_MIN_S = 0.10
HEARTBEAT_MAX_S = 0.20
"""允许区间：再快没必要（挤占串口），再慢裕量不足（> 200 ms）。"""

DEFAULT_ROI_TIMEOUT_S = 5.0
MAX_SP_SOURCE_AUTO = "auto"
MAX_SP_SOURCE_CONFIG = "config"
MAX_SP_SOURCES = (MAX_SP_SOURCE_AUTO, MAX_SP_SOURCE_CONFIG)

SP_CHANGE_EPS = 0.05
"""SP 变化小于该值（count/50ms）且未到心跳时间 → 不重复下发。"""

TIME_EPS = 1e-9
"""时间比较容差：0.05 s tick 累加会产生浮点误差，避免 0.1499999 < 0.15 漏跳。"""

MAX_SP_PROBE_WAIT_S = 3.0
"""发出 ``?`` 后等待 ``MS=`` 回显的时间；超时告警并回退 ``~max_sp``。"""

QUERY_COMMAND_LINE = "?\n"
"""只读参数查询。固件 ``?`` 回 ``PAR: ... MS=...``（panel/cmd.cpp）。"""

ST_COMMAND_LINE = command.ST_COMMAND

#: raw 通道仲裁结果
RAW_DECISION_DISABLED = "disabled"     # 通道关闭：忽略（不回 REJECT）
RAW_DECISION_REJECTED = "rejected"     # 未接管 / 只读接口拒绝
RAW_DECISION_ALLOWED = "allowed"

READ_ONLY_REJECT_REASON = "read-only interface"
"""``command.validate_raw_command`` 对一切写命令返回的固定原因。"""

#: 车端参数回显里的 ``KEY=value``（KEY 只取 1~2 个大写字母：P/D/O/MS/SP…）。
#: 四字母以上的 ``CTRL=`` / ``MAXDIST=`` 等不会被误配。
_PARAM_TOKEN_RE = re.compile(r"(?:^|[\s:])([A-Z]{1,2})=(-?\d+(?:\.\d+)?)(?=\s|$)")

#: ``/balance_car/bridge_state`` 里优先展示的回显字段
_ECHO_FIELDS = ("P", "D", "O", "MS", "SP")


def parse_param_echo(text):
    """解析固件 ``?`` 回显里的 ``KEY=number``，返回 ``{str: float}``。

    例：``PAR: CTRL=PID_STEP ... P=600.0000 D=2.0000 O=0.5000 SP=0.000 MS=10.800``
    → ``{"P": 600.0, "D": 2.0, "O": 0.5, "SP": 0.0, "MS": 10.8}``。

    纯函数：非 ``PAR`` 行、非数值字段、四字母以上键一律忽略；不抛异常。
    """
    if not text:
        return {}
    body = text.strip()
    if not body.upper().startswith("PAR"):
        return {}
    params = {}
    for key, value in _PARAM_TOKEN_RE.findall(body):
        try:
            params[key] = float(value)
        except (TypeError, ValueError):
            continue
    return params


def format_max_sp_units(max_sp):
    """``8`` → ``"8.000 count/50ms = 14.816 mm/s"``（日志/状态里同时显示两种单位）。"""
    value = float(max_sp)
    return "{0:.3f} count/50ms = {1:.3f} mm/s".format(
        value, value * protocol.MM_S_PER_COUNT_PER_50MS)


def clamp_heartbeat_s(value):
    """心跳周期钳到 [0.10, 0.20] s；返回 ``(有效值, 是否越界)``。"""
    try:
        requested = float(value)
    except (TypeError, ValueError):
        requested = DEFAULT_HEARTBEAT_S
    if requested < HEARTBEAT_MIN_S:
        return HEARTBEAT_MIN_S, True
    if requested > HEARTBEAT_MAX_S:
        return HEARTBEAT_MAX_S, True
    return requested, False


class ControlArbiter(object):
    """命令接口层的唯一写口：仲裁、限速、心跳、撤销、回显解析。

    参数
    ----
    link          : 具备 ``write_line(text) -> bool`` 与 ``connected`` 属性的对象
                    （节点传 ``_SerialReader``；测试传假串口）。
    now_fn        : 单调时钟函数，默认 ``time.time``；节点传 ``_monotonic``。
    log_fn        : ``log_fn(level, message, key, period=5.0)``，与节点
                    ``log_throttled`` 同签名。
    reply_fn      : ``reply_fn(text)`` → ``~reply_topic``。
    state_fn      : ``state_fn(text)`` → ``/balance_car/bridge_state``。
    """

    def __init__(self, link=None, now_fn=None, log_fn=None, reply_fn=None,
                 state_fn=None, cmd_vel_timeout=0.5, roi_timeout_s=5.0,
                 heartbeat_s=DEFAULT_HEARTBEAT_S, cmd_vel_rate=10.0,
                 max_sp=8.0, max_sp_source=MAX_SP_SOURCE_AUTO,
                 control_enabled=False, enable_raw_cmd=False):
        self._link = link
        self._now = now_fn if now_fn is not None else time.time
        self._log_fn = log_fn
        self._reply_fn = reply_fn
        self._state_fn = state_fn

        self.cmd_vel_timeout = max(0.05, float(cmd_vel_timeout))
        self.roi_timeout_s = max(0.1, float(roi_timeout_s))
        self.heartbeat_requested = float(heartbeat_s)
        self.heartbeat_s, self.heartbeat_clamped = clamp_heartbeat_s(heartbeat_s)
        self.cmd_vel_rate = max(1.0, float(cmd_vel_rate))

        configured = abs(float(max_sp))
        if configured <= 0.0:
            configured = 8.0
        self.configured_max_sp = configured
        self.effective_max_sp = configured

        source = str(max_sp_source).strip().lower()
        if source not in MAX_SP_SOURCES:
            self._log("warn",
                      "max_sp_source={0!r} 非法，回退 auto（auto|config）".format(max_sp_source),
                      key="max-sp-source", period=10.0)
            source = MAX_SP_SOURCE_AUTO
        self.max_sp_source = source
        self.enable_raw_cmd = bool(enable_raw_cmd)

        self.parsed_params = {}
        self.state = STATE_TAKEN_OVER if control_enabled else STATE_READONLY
        self.reason = "control_enabled" if control_enabled else "startup"

        now = self._now()
        self._last_cmd_vel_time = now
        self._last_sp = None
        self._last_sp_send = 0.0
        self._revoked = False
        self._shutdown_done = False
        self._ms_probe_deadline = None

        if self.heartbeat_clamped:
            self._log("warn",
                      "sp_heartbeat_s={0:.3f} 越界，钳位到 {1:.3f}s（允许 0.10~0.20）".format(
                          self.heartbeat_requested, self.heartbeat_s),
                      key="heartbeat-clamp", period=10.0)
        self._publish_state()

    # ------------------------------------------------------------------
    # 基础查询 / 写口
    # ------------------------------------------------------------------
    @property
    def is_connected(self):
        """串口当前是否可写（link 无 ``connected`` 属性时按“可用”处理）。"""
        if self._link is None:
            return False
        return bool(getattr(self._link, "connected", True))

    def is_taken_over(self):
        return self.state == STATE_TAKEN_OVER

    def state_string(self):
        """``/balance_car/bridge_state`` 内容（同时含 count/50ms 与 mm/s）。"""
        return (
            "control={0} reason={1} max_sp={2} sp_source={3} "
            "heartbeat_s={4:.3f} roi_timeout_s={5:.2f} serial={6}").format(
                self.state, self.reason, format_max_sp_units(self.effective_max_sp),
                self.max_sp_source, self.heartbeat_s, self.roi_timeout_s,
                "connected" if self.is_connected else "offline")

    def _log(self, level, message, key="arbiter", period=5.0):
        if self._log_fn is None:
            return
        try:
            self._log_fn(level, message, key, period)
        except TypeError:  # 兼容只接受 (level, message) 的注入回调
            self._log_fn(level, message)

    def _reply(self, text):
        if self._reply_fn is not None:
            self._reply_fn(text)

    def _publish_state(self):
        if self._state_fn is not None:
            self._state_fn(self.state_string())

    def _set_state(self, state, reason):
        self.state = state
        self.reason = reason
        self._publish_state()

    def _write(self, line):
        """唯一串口写口；未连接/写失败返回 False（不抛异常）。"""
        if not self.is_connected:
            return False
        try:
            return bool(self._link.write_line(line))
        except Exception:  # 写口异常不能把 ROS 定时器/串口线程带死
            return False

    def _write_sp(self, sp):
        """写一行 ``SP``；时间戳按“尝试时刻”更新，避免断线时每个 tick 重试刷屏。"""
        line = command.format_sp_command(sp)
        ok = self._write(line)
        self._last_sp = float(sp)
        self._last_sp_send = self._now()
        if ok:
            self._log("debug", "下发 {0!r}".format(line.strip()), key="sp-write", period=1.0)
        return ok

    # ------------------------------------------------------------------
    # 串口生命周期
    # ------------------------------------------------------------------
    def on_connected(self, is_reconnect=False):
        """串口（重新）连上：发 ``?`` 查询；只有已接管才发 ``SP 0``。"""
        now = self._now()
        self._last_sp = None
        self._last_sp_send = 0.0
        self._revoked = False
        ok_query = self._write(QUERY_COMMAND_LINE)
        if self.max_sp_source == MAX_SP_SOURCE_AUTO:
            self._ms_probe_deadline = now + MAX_SP_PROBE_WAIT_S
        self._log("info",
                  "串口{0}：发送 ? 查询（只读，等待 MS= 回显）sent={1}".format(
                      "重连" if is_reconnect else "已连接", ok_query),
                  key="serial-connect", period=1.0)

        if self.state == STATE_TAKEN_OVER:
            ok_sp = self._write_sp(0.0)
            self.reason = "reconnect_rezero" if is_reconnect else "takeover_on_connect"
            if is_reconnect:
                self._log("warn",
                          "串口重连后重新归零：SP 0 sent={0}；保持已接管"
                          "（车端可能已复位）".format(ok_sp),
                          key="reconnect-rezero", period=1.0)
                self._reply("ARBITRATION: taken_over re-zero after reconnect "
                            "(SP 0 sent={0})".format(ok_sp))
            else:
                self._reply("ARBITRATION: taken_over on serial connect "
                            "(SP 0 sent={0})".format(ok_sp))
        else:
            self.reason = "reconnect_readonly" if is_reconnect else "serial_connected"
            self._log("info",
                      "只读状态：串口连上后不发任何运动命令（仅 ? 查询）",
                      key="readonly-connect", period=1.0)
            self._reply("ARBITRATION: readonly on serial {0} "
                        "(no motion command sent)".format(
                            "reconnect" if is_reconnect else "connect"))
        self._last_cmd_vel_time = now
        self._publish_state()

    def on_disconnected(self):
        """串口断开：只清发送缓存，不改控制权状态。"""
        self._last_sp = None
        self._last_sp_send = 0.0
        self._revoked = False
        self.reason = "serial_lost" if self.state == STATE_TAKEN_OVER else self.reason
        self._log("warn", "串口断开：等待重连（不会自动接管/自动重新接管）",
                  key="serial-lost", period=2.0)
        self._publish_state()

    # ------------------------------------------------------------------
    # 控制权服务
    # ------------------------------------------------------------------
    def takeover(self):
        """``~takeover``：显式接管。返回 ``(success, message)``。"""
        if self.state == STATE_TAKEN_OVER:
            return True, "already taken over (control=taken_over)"
        if not self.is_connected:
            self._log("error", "接管被拒绝：串口未连接，无法确认车端状态",
                      key="takeover-no-serial", period=5.0)
            self._reply("ARBITRATION: takeover rejected (serial offline)")
            return False, "serial not available; takeover rejected"
        ok_sp = self._write_sp(0.0)
        now = self._now()
        self._last_cmd_vel_time = now
        self._revoked = False
        self._set_state(STATE_TAKEN_OVER, "takeover")
        message = "taken_over SP 0 sent={0}".format(ok_sp)
        self._log("info", "控制权接管：{0}（此后 /cmd_vel 才会写串口）".format(message),
                  key="takeover", period=1.0)
        self._reply("ARBITRATION: " + message)
        return True, message

    def release(self, reason="release_requested"):
        """``~release`` / ROI 超时：发一次 ``SP 0`` 后回到只读。"""
        if self.state != STATE_TAKEN_OVER:
            return True, "already read-only (control=readonly)"
        ok_sp = self._write_sp(0.0)
        self._last_sp = 0.0
        self._revoked = False
        self._set_state(STATE_READONLY, reason)
        message = "released reason={0} SP 0 sent={1} control=readonly".format(reason, ok_sp)
        self._log("warn" if reason == "roi_timeout" else "info",
                  "控制权释放：{0}".format(message),
                  key="release", period=1.0)
        self._reply("ARBITRATION: " + message)
        return True, message

    def stop(self):
        """``~stop`` / ``~estop``：**任何状态**都发 ``ST`` + ``SP 0``，并置只读。"""
        ok_st = self._write(ST_COMMAND_LINE)
        ok_sp = self._write_sp(0.0)
        self._last_sp = 0.0
        self._revoked = False
        was = self.state
        self._set_state(STATE_READONLY, "stopped")
        message = "stopped ST sent={0} SP 0 sent={1} control=readonly (was {2})".format(
            ok_st, ok_sp, was)
        self._log("warn", "安全停止：{0}".format(message),
                  key="stop", period=1.0)
        self._reply("ARBITRATION: " + message)
        return (ok_st or ok_sp), message

    # ------------------------------------------------------------------
    # /cmd_vel 与心跳 / 撤销
    # ------------------------------------------------------------------
    def on_cmd_vel(self, linear_x_m_s):
        """``/cmd_vel`` 入口。只读时忽略（不写串口），接管后映射为 ``SP``。"""
        now = self._now()
        if self.state != STATE_TAKEN_OVER:
            self._log("warn", "未接管，忽略 cmd_vel（control=readonly，不写串口）",
                      key="cmd-vel-readonly", period=5.0)
            return False

        self._last_cmd_vel_time = now
        self._revoked = False
        sp = command.clamp_to_sp(linear_x_m_s, self.effective_max_sp)

        # 值几乎不变且未到心跳时间 → 不重复写（避免 115200/9600 链路被命令挤占）
        if (self._last_sp is not None
                and abs(sp - self._last_sp) < SP_CHANGE_EPS
                and (now - self._last_sp_send) < self.heartbeat_s - TIME_EPS):
            return True
        if (self._last_sp is not None
                and (now - self._last_sp_send) < (1.0 / self.cmd_vel_rate)):
            return True
        self._write_sp(sp)
        return True

    def tick(self):
        """看门狗 tick（节点按 10 Hz 调用）：断流撤销、ROI 释放、SP 心跳、MS 回退。"""
        if self._shutdown_done:
            return
        now = self._now()

        # ? 回显超时：解析不到 MS → 告警并回退 ~max_sp（不写车端）
        if (self.max_sp_source == MAX_SP_SOURCE_AUTO
                and self._ms_probe_deadline is not None
                and now >= self._ms_probe_deadline):
            self._ms_probe_deadline = None
            self._log("warn",
                      "未解析到车端 MS= 回显，回退 ~max_sp={0}（不写 MS）".format(
                          format_max_sp_units(self.configured_max_sp)),
                      key="max-sp-fallback", period=10.0)
            self._reply("ARBITRATION: max_sp fallback ~max_sp={0}".format(
                format_max_sp_units(self.configured_max_sp)))
            self._publish_state()

        if self.state != STATE_TAKEN_OVER:
            return

        idle = now - self._last_cmd_vel_time
        if idle >= self.roi_timeout_s:
            self.release("roi_timeout")
            return

        if idle >= self.cmd_vel_timeout:
            # 上游断流：撤销一次速度，心跳停止（绝不靠心跳维持旧速度）
            if not self._revoked:
                ok_sp = self._write_sp(0.0)
                self._revoked = True
                self.reason = "upstream_lost"
                self._publish_state()
                self._log("warn",
                          "cmd_vel 超时 {0:.2f}s：撤销速度 SP 0 sent={1}；"
                          "心跳停止（上游断流不被心跳掩盖）".format(
                              self.cmd_vel_timeout, ok_sp),
                          key="cmd-vel-timeout", period=1.0)
                self._reply("ARBITRATION: upstream cmd_vel timeout {0:.2f}s, "
                            "velocity revoked (SP 0 sent={1})".format(
                                self.cmd_vel_timeout, ok_sp))
            return

        # 上游有效：按心跳周期重发当前 SP（固件 500ms 超时，0.15s 留裕量）
        if (now - self._last_sp_send) >= self.heartbeat_s - TIME_EPS:
            sp = self._last_sp if self._last_sp is not None else 0.0
            self._write_sp(sp)

    # ------------------------------------------------------------------
    # 车端回显 / raw 通道
    # ------------------------------------------------------------------
    def observe_echo(self, text):
        """解析 ``?`` 回显：``max_sp_source=auto`` 时采用车端 ``MS``（只读）。"""
        body = (text or "").strip()
        if not body.upper().startswith("PAR"):
            return False
        params = parse_param_echo(body)
        if not params:
            return False
        self.parsed_params.update(params)
        details = " ".join(
            "{0}={1:g}".format(key, params[key]) for key in _ECHO_FIELDS if key in params)

        if "MS" not in params:
            self._log("warn", "PAR 回显未包含 MS=；保持当前上限 {0}".format(
                format_max_sp_units(self.effective_max_sp)),
                key="ms-missing", period=10.0)
            return False

        self._ms_probe_deadline = None
        firmware_ms = abs(float(params["MS"]))
        if firmware_ms <= 0.0:
            self._log("warn", "车端 MS={0} 非法；保持当前上限".format(params["MS"]),
                      key="ms-invalid", period=10.0)
            return False

        if self.max_sp_source == MAX_SP_SOURCE_CONFIG:
            self._log("info",
                      "车端参数回显：{0}；max_sp_source=config，继续用 ~max_sp={1}"
                      "（不写 MS）".format(details, format_max_sp_units(self.effective_max_sp)),
                      key="par-echo", period=5.0)
            return True

        changed = abs(firmware_ms - self.effective_max_sp) > 1e-9
        self.effective_max_sp = firmware_ms
        self._log("info",
                  "车端参数回显：{0}；max_sp 采用车端 MS={1}".format(
                      details, format_max_sp_units(self.effective_max_sp)),
                  key="par-echo", period=5.0)
        if changed and self.state == STATE_TAKEN_OVER and self._last_sp is not None:
            if abs(self._last_sp) > self.effective_max_sp + 1e-9:
                clamped = command.clamp(self._last_sp,
                                        -self.effective_max_sp, self.effective_max_sp)
                self._write_sp(clamped)
                self._log("warn", "车端 MS 变小，当前 SP 已重新钳位到 {0:.3f}".format(clamped),
                          key="sp-reclamp", period=5.0)
        self._publish_state()
        return True

    def check_raw(self, line):
        """``~raw_cmd_topic`` 准入：通道开关 → 接管 → 只读查询白名单。

        返回 ``(decision, reason, payload)``；``decision`` 取
        ``RAW_DECISION_DISABLED|REJECTED|ALLOWED``。只有 ``?`` / ``!`` 能通过，
        其余一律 ``read-only interface``（不写车端）。
        """
        if not self.enable_raw_cmd:
            return (RAW_DECISION_DISABLED,
                    "raw_cmd disabled (~enable_raw_cmd=false)", None)
        if self.state != STATE_TAKEN_OVER:
            return (RAW_DECISION_REJECTED,
                    READ_ONLY_REJECT_REASON + ": 未接管（先 rosservice call ~takeover）",
                    None)
        ok, reason = command.validate_raw_command(line)
        if not ok:
            return (RAW_DECISION_REJECTED, reason, None)
        return (RAW_DECISION_ALLOWED, "", line.strip())

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------
    def shutdown(self):
        """退出：只在“已接管”时补一次 ``SP 0``；只读退出零运动写入。"""
        if self._shutdown_done:
            return
        self._shutdown_done = True
        if self.state == STATE_TAKEN_OVER:
            ok_sp = self._write_sp(0.0)
            self._log("info", "退出前已下发 SP 0（接管中）sent={0}".format(ok_sp),
                      key="shutdown", period=1.0)
        else:
            self._log("info", "只读退出：不下发任何运动命令", key="shutdown", period=1.0)
