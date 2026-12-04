# -*- coding: utf-8 -*-
"""pytest：控制权仲裁状态机（假串口 + 假时钟，离线、不连车）。

覆盖命令接口层的硬约束：

* 默认只读：启动/串口连上/重连只发 ``?``，零运动命令；
* 未接管时 ``/cmd_vel`` 不写串口；
* 接管后 ``/cmd_vel`` 写 ``SP -x``，SP 心跳间隔 <= 0.2 s；
* 重连（未接管）零运动命令；重连（已接管）重新发一次 ``SP 0`` 并保持接管；
* ``~release`` 回只读；``~stop`` 发 ``ST`` + ``SP 0`` 并置未接管；
* ROI 超时自动释放；上游 cmd_vel 断流后撤销且心跳停止；
* ``max_sp`` 从 ``PAR: ... MS=10.8 ...`` 取有效值，且全程不写 ``MS``；
* ``enable_raw_cmd`` 默认关；开启后未接管拒绝；``O 1.5`` 返回 ``read-only interface``。

运行（宿主 Windows py3 或 Jetson py2.7 均可，不依赖 ROS）：

    python -m pytest test/test_arbitration.py -v
"""

import os
import sys

import pytest

PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC_DIR = os.path.join(PKG_ROOT, "src")
if SRC_DIR not in sys.path:
    sys.path.insert(0, SRC_DIR)

from balance_car_bridge import arbitration, command  # noqa: E402


# ---------------------------------------------------------------------------
# 测试替身：假时钟 + 假串口（记录 write_line 的“时刻 + 行”）
# ---------------------------------------------------------------------------
class FakeClock(object):
    def __init__(self, start=1000.0):
        self.t = float(start)

    def now(self):
        return self.t

    def advance(self, dt):
        self.t += float(dt)
        return self.t


class FakeLink(object):
    """注入给 ControlArbiter 的假串口；``connected`` 可模拟掉线。"""

    def __init__(self, clock):
        self.clock = clock
        self.connected = True
        self.calls = []  # [(t, text), ...]

    def write_line(self, text):
        self.calls.append((self.clock.t, text))
        return True

    @property
    def lines(self):
        return [text for _, text in self.calls]

    def clear(self):
        self.calls = []


class Harness(object):
    def __init__(self, **kwargs):
        self.clock = FakeClock()
        self.link = FakeLink(self.clock)
        self.logs = []
        self.replies = []
        self.states = []
        options = dict(
            link=self.link,
            now_fn=self.clock.now,
            log_fn=self._log,
            reply_fn=self.replies.append,
            state_fn=self.states.append,
        )
        options.update(kwargs)
        self.arb = arbitration.ControlArbiter(**options)

    def _log(self, level, message, key, period=5.0):
        self.logs.append((level, message, key))

    def advance(self, dt):
        self.clock.advance(dt)

    def tick_until(self, duration, step=0.05):
        end = self.clock.t + float(duration)
        while self.clock.t < end - 1e-9:
            self.advance(min(step, end - self.clock.t))
            self.arb.tick()

    def texts(self):
        return self.link.lines

    def sp_values(self):
        values = []
        for line in self.link.lines:
            if line.startswith("SP "):
                values.append(float(line.split()[1]))
        return values


def _log_contains(logs, needle):
    return any(needle in message for _, message, _ in logs)


# ---------------------------------------------------------------------------
# 默认只读
# ---------------------------------------------------------------------------
def test_startup_connect_writes_only_query():
    h = Harness()
    assert h.arb.state == arbitration.STATE_READONLY
    assert h.states and h.states[0].startswith("control=readonly")

    h.arb.on_connected()
    assert h.texts() == ["?\n"], "默认只读：连上只允许发 ? 查询"

    # 节点存活期间也不许自发运动命令（tick 1s，含心跳周期）
    h.tick_until(1.0)
    assert h.texts() == ["?\n"]


def test_cmd_vel_ignored_while_readonly():
    h = Harness()
    h.arb.on_connected()
    h.link.clear()

    assert h.arb.on_cmd_vel(0.5) is False
    h.tick_until(1.0)
    assert h.texts() == [], "未接管时 /cmd_vel 不得写串口"
    assert _log_contains(h.logs, "未接管，忽略 cmd_vel")


# ---------------------------------------------------------------------------
# 接管 / 心跳 / 释放 / 停止
# ---------------------------------------------------------------------------
def test_takeover_then_cmd_vel_and_heartbeat_interval():
    h = Harness(cmd_vel_timeout=1.0)
    h.arb.on_connected()
    h.link.clear()

    ok, message = h.arb.takeover()
    assert ok is True
    assert "taken_over" in message
    assert h.texts() == ["SP 0.000\n"], "接管瞬间发一次 SP 0（明确接管=明确要控车）"
    assert h.arb.state == arbitration.STATE_TAKEN_OVER
    assert any("ARBITRATION: taken_over" in text for text in h.replies)

    # 接管后 cmd_vel → SP（SP>0=后退，所以前进 linear.x>0 → SP 为负）
    h.link.clear()
    h.advance(0.1)  # 越过 cmd_vel_rate 的最低下发间隔（10 Hz）
    h.arb.on_cmd_vel(0.2)
    assert len(h.link.lines) == 1
    assert h.link.lines[0].startswith("SP -")
    assert h.sp_values()[0] == pytest.approx(command.clamp_to_sp(0.2, 8.0))

    # 心跳：只靠 tick，间隔应 ≈0.15s（<=0.2s，且不高于 cmd_vel_rate 的 10Hz 下限 0.1s）
    h.tick_until(0.8, step=0.1)  # 节点 tick 周期就是 0.1s
    times = [t for t, _ in h.link.calls]
    assert len(times) >= 4, "0.8s 内应至少 4 次 SP（含 cmd_vel 那次 + 心跳）"
    gaps = [times[i + 1] - times[i] for i in range(len(times) - 1)]
    assert max(gaps) <= 0.2 + 1e-6, gaps
    assert min(gaps) >= 0.1 - 1e-6, gaps
    assert all(text.startswith("SP -") for _, text in h.link.calls)


def test_release_sends_sp_zero_and_returns_readonly():
    h = Harness()
    h.arb.on_connected()
    h.arb.takeover()
    h.advance(0.1)
    h.arb.on_cmd_vel(0.2)
    h.link.clear()

    ok, message = h.arb.release("release_requested")
    assert ok is True
    assert "released" in message
    assert h.texts() == ["SP 0.000\n"]
    assert h.arb.state == arbitration.STATE_READONLY

    h.link.clear()
    h.arb.on_cmd_vel(0.5)
    h.tick_until(1.0)
    assert h.texts() == [], "释放后不再发任何运动命令"


def test_stop_always_sends_st_and_sp_zero_and_readonly():
    # 已接管状态
    h = Harness()
    h.arb.on_connected()
    h.arb.takeover()
    h.link.clear()
    ok, message = h.arb.stop()
    assert ok is True
    assert "stopped" in message
    assert h.texts() == ["ST\n", "SP 0.000\n"]
    assert h.arb.state == arbitration.STATE_READONLY

    # 只读状态也允许安全越权
    h2 = Harness()
    h2.arb.on_connected()
    h2.link.clear()
    ok2, _ = h2.arb.stop()
    assert ok2 is True
    assert h2.texts() == ["ST\n", "SP 0.000\n"]
    assert h2.arb.state == arbitration.STATE_READONLY


# ---------------------------------------------------------------------------
# 串口重连
# ---------------------------------------------------------------------------
def test_reconnect_while_readonly_sends_no_motion_command():
    h = Harness()
    h.arb.on_connected()
    h.link.connected = False
    h.arb.on_disconnected()
    h.link.connected = True
    h.link.clear()

    h.arb.on_connected(is_reconnect=True)
    assert h.texts() == ["?\n"], "只读重连只允许 ? 查询"
    assert h.arb.state == arbitration.STATE_READONLY


def test_reconnect_while_taken_over_rezeros_and_keeps_control():
    h = Harness()
    h.arb.on_connected()
    h.arb.takeover()
    h.advance(0.1)
    h.arb.on_cmd_vel(0.2)

    h.link.connected = False
    h.arb.on_disconnected()
    h.link.connected = True
    h.link.clear()

    h.arb.on_connected(is_reconnect=True)
    assert h.texts()[0] == "?\n"
    assert "SP 0.000\n" in h.texts(), "已接管重连必须重新发一次 SP 0（车端可能复位）"
    assert h.arb.state == arbitration.STATE_TAKEN_OVER, "重连必须保持接管"
    assert _log_contains(h.logs, "重连后重新归零")


# ---------------------------------------------------------------------------
# ROI / 上游断流
# ---------------------------------------------------------------------------
def test_roi_timeout_auto_releases():
    h = Harness(roi_timeout_s=5.0)
    h.arb.on_connected()
    h.arb.takeover()

    h.tick_until(4.8)
    assert h.arb.state == arbitration.STATE_TAKEN_OVER, "未到 ROI 不应释放"

    h.tick_until(0.4)  # 累计 > 5.0s
    assert h.arb.state == arbitration.STATE_READONLY
    assert h.arb.reason == "roi_timeout"
    assert _log_contains(h.logs, "roi_timeout")
    assert any("SP 0.000\n" == line for line in h.texts())

    h.link.clear()
    h.tick_until(1.0)
    assert h.texts() == [], "ROI 释放后心跳必须停止"


def test_upstream_timeout_revokes_and_stops_heartbeat():
    h = Harness(cmd_vel_timeout=0.5, roi_timeout_s=5.0)
    h.arb.on_connected()
    h.arb.takeover()
    h.advance(0.1)
    h.arb.on_cmd_vel(0.2)
    h.link.clear()

    # 0.45s 内仍有心跳（上游还在有效期内）
    h.tick_until(0.45)
    assert h.texts() and all(line.startswith("SP -") for line in h.texts())

    # 越过 cmd_vel_timeout：撤销一次 SP 0，心跳停止
    h.tick_until(0.2)
    assert h.texts()[-1] == "SP 0.000\n"
    assert h.arb.state == arbitration.STATE_TAKEN_OVER
    assert h.arb.reason == "upstream_lost"
    assert _log_contains(h.logs, "cmd_vel 超时")

    h.link.clear()
    h.tick_until(3.0)  # 累计约 3.65s < ROI 5s
    assert h.texts() == [], "上游断流后心跳不得维持旧速度"
    assert h.arb.state == arbitration.STATE_TAKEN_OVER

    # 新的 cmd_vel 恢复写入（不再有旧速度）：linear.x<0 → SP 为正
    h.arb.on_cmd_vel(-0.2)
    assert h.sp_values()[-1] > 0.0


# ---------------------------------------------------------------------------
# 限速 / 单位
# ---------------------------------------------------------------------------
def test_max_sp_auto_parses_firmware_ms_without_writing_ms():
    h = Harness(max_sp=8.0, max_sp_source="auto")
    h.arb.on_connected()
    h.link.clear()

    echo = (
        "PAR: CTRL=PID_STEP PROFILE=9 TURN=2 MOVE=7 MOTION=3 DIST=1 SPEEDPI=1 "
        "MAXDIST=1000 ENC=1 VEL=ENC1_LPF IMUT=1 SPEEDRAMP=1 BRAKEENV=2 PIHEAD=1 "
        "CMDLEN=1 FIXGOAL=1 FW=20261202F P=600.0000 D=2.0000 O=0.5000 "
        "SAVED=1 SP=0.000 MS=10.800")
    assert h.arb.observe_echo(echo) is True
    assert h.arb.effective_max_sp == pytest.approx(10.8)
    assert h.arb.parsed_params["MS"] == pytest.approx(10.8)
    assert h.arb.parsed_params["P"] == pytest.approx(600.0)
    assert h.arb.parsed_params["D"] == pytest.approx(2.0)
    assert h.arb.parsed_params["O"] == pytest.approx(0.5)

    state = h.arb.state_string()
    assert "max_sp=10.800 count/50ms = 20.002 mm/s" in state
    assert "sp_source=auto" in state

    # 绝不写车端 MS（也不写任何命令）：解析路径只读
    assert h.texts() == []
    assert all("MS" not in line for line in h.texts())

    # 之后 cmd_vel 用 10.8 作为有效上限
    h.arb.takeover()
    h.link.clear()
    h.advance(0.1)
    h.arb.on_cmd_vel(10.0)
    assert h.sp_values() == [pytest.approx(-10.8)]


def test_max_sp_config_mode_ignores_firmware_ms():
    h = Harness(max_sp=8.0, max_sp_source="config")
    h.arb.on_connected()
    h.arb.observe_echo("PAR: ... MS=10.800 P=600.0000")
    assert h.arb.effective_max_sp == pytest.approx(8.0)
    assert "sp_source=config" in h.arb.state_string()
    assert h.texts() == ["?\n"]


def test_max_sp_fallback_warns_when_no_ms_echo():
    h = Harness(max_sp=8.0, max_sp_source="auto")
    h.arb.on_connected()
    h.tick_until(arbitration.MAX_SP_PROBE_WAIT_S + 0.2)
    assert h.arb.effective_max_sp == pytest.approx(8.0)
    assert _log_contains(h.logs, "未解析到车端 MS")
    assert h.texts() == ["?\n"], "回退也不写车端"


def test_max_sp_units_formatter():
    assert arbitration.format_max_sp_units(8.0) == "8.000 count/50ms = 14.816 mm/s"


def test_heartbeat_clamped_into_safe_window():
    assert Harness(heartbeat_s=0.5).arb.heartbeat_s == pytest.approx(0.2)
    assert Harness(heartbeat_s=0.01).arb.heartbeat_s == pytest.approx(0.1)
    assert Harness(heartbeat_s=0.15).arb.heartbeat_s == pytest.approx(0.15)


# ---------------------------------------------------------------------------
# control_enabled 启动即接管 / 退出
# ---------------------------------------------------------------------------
def test_control_enabled_true_starts_taken_over_and_rezeros_on_connect():
    h = Harness(control_enabled=True)
    assert h.arb.state == arbitration.STATE_TAKEN_OVER
    h.arb.on_connected()
    assert h.texts() == ["?\n", "SP 0.000\n"]


def test_shutdown_only_writes_when_taken_over():
    h = Harness()
    h.arb.on_connected()
    h.link.clear()
    h.arb.shutdown()
    assert h.texts() == [], "只读退出不得写运动命令"

    h2 = Harness()
    h2.arb.on_connected()
    h2.arb.takeover()
    h2.link.clear()
    h2.arb.shutdown()
    assert h2.texts() == ["SP 0.000\n"]


# ---------------------------------------------------------------------------
# raw_cmd 通道：默认禁用 / 必须接管 / 只读白名单
# ---------------------------------------------------------------------------
def test_raw_cmd_disabled_by_default():
    h = Harness()
    h.arb.on_connected()
    h.arb.takeover()
    h.link.clear()
    decision, reason, payload = h.arb.check_raw("O 1.5")
    assert decision == arbitration.RAW_DECISION_DISABLED
    assert payload is None
    assert h.texts() == [], "通道关闭时不得写串口"


def test_raw_cmd_requires_takeover():
    h = Harness(enable_raw_cmd=True)
    h.arb.on_connected()
    decision, reason, payload = h.arb.check_raw("?")
    assert decision == arbitration.RAW_DECISION_REJECTED
    assert "read-only interface" in reason
    assert payload is None


def test_raw_cmd_rejects_parameter_writes_when_taken_over():
    h = Harness(enable_raw_cmd=True)
    h.arb.on_connected()
    h.arb.takeover()
    h.link.clear()

    for line in ("O 1.5", "P 600", "D 2", "K 0.1", "X 0.02", "I 0",
                 "N 0.8", "M 0.5", "Y 1", "SAVE", "LOAD", "DEF", "MS 30", "SP 5"):
        decision, reason, payload = h.arb.check_raw(line)
        assert decision == arbitration.RAW_DECISION_REJECTED, line
        assert reason == command.READ_ONLY_REJECT_REASON, (line, reason)
        assert payload is None

    # 只读查询放行
    decision, reason, payload = h.arb.check_raw("?")
    assert decision == arbitration.RAW_DECISION_ALLOWED
    assert reason == ""
    assert payload == "?"

    # check_raw 只做准入判断，本身不写串口
    assert h.texts() == []


def test_parse_param_echo_ignores_non_numeric_and_long_keys():
    params = arbitration.parse_param_echo(
        "PAR: CTRL=PID_STEP MAXDIST=1000 P=600.0000 MS=10.800 FW=20261202F")
    assert params == {"P": 600.0, "MS": 10.8}
    assert arbitration.parse_param_echo("SP ok 0.000") == {}
    assert arbitration.parse_param_echo("") == {}
