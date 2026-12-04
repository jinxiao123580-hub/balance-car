# -*- coding: utf-8 -*-
"""pytest 回归：``balance_car_bridge.protocol`` + ``command`` × 项目真实日志。

本文件**不依赖 ROS、不依赖 pyserial、不开串口**，纯 Python 即可运行；
代码同时兼容 Python 2.7 与 Python 3.6（Melodic 的两种解释器路径）：

.. code-block:: bash

    # 宿主 py3.6（任务验收）
    python3 -m pytest test/test_protocol.py -v
    # 宿主 py2.7（只有 Melodic 官方 rospy 的机器）
    python  -m pytest test/test_protocol.py -v
    # 本机 Windows 开发环境
    C:\\Users\\10905\\miniconda3\\envs\\kalman_ble\\python.exe -m pytest test/test_protocol.py -v

回归素材
--------
``docs/validation/analysis/20261123-phaseA/*.log`` —— 2026-11-23 A 阶段真机录制的
D/G 混合文本（静态站立 + 参数扫频）。这些日志就是固件当前遥测格式的**事实样本**：
每行都必须能解析，字段范围必须落在物理合理区间内，且换算标度必须与
``software/firmware/src/panel/telemetry.cpp`` 的注释一致。

日志目录可用环境变量 ``BALANCE_CAR_LOG_DIR`` 覆盖（例如包被拷到没有 docs/ 的地方）。
"""

import io
import math
import os
import sys

import pytest

# --- 路径与 import：catkin 包根 / <pkg_root>/src 下的 Python 包 ---------------
PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC_DIR = os.path.join(PKG_ROOT, "src")
if SRC_DIR not in sys.path:
    sys.path.insert(0, SRC_DIR)
# .../balance-car-showcase/ros1_ws/src/balance_car_bridge -> 仓库根
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(PKG_ROOT)))

from balance_car_bridge import command, protocol  # noqa: E402

LOG_DIR = os.environ.get(
    "BALANCE_CAR_LOG_DIR",
    os.path.join(REPO_ROOT, "docs", "validation", "analysis", "20261123-phaseA"),
)

# 真实日志里的前两行（static20.log），作为“列号 → 物理量”的黄金样本。
# 期望值全部按 telemetry.cpp 的注释手算，不调用被测的换算表，避免自证循环。
GOLDEN_G_LINE = "G,94246,-60150,-11321,298,390,-440,0,150"
#            ms=94246, pos=-60150(×100 count), speed=-11321(×1000 count/50ms),
#            pitch=298(×100 deg), target=390(×100 deg), hz=-440, requested=0(×1000 deg),
#            btRx=150
GOLDEN_D_LINE = (
    "D,94496,364,-118,341,257,-154,102,31,1000,0,0,0,54,54,54,0,-3143,-820,0,-3143,"
    "0,0,-63450,63450,637,0,54,54,-37,510,446,89,25,54,3143,-31,0,31,31,25,1,855,70,"
    "0,1865,877,1415,-510,593,0,0,0,0,0,0,49790,5,0,0,0,0,1,0,0,0,0,0,0,0,5000,300,"
    "0,0,1000"
)


def _is_finite(value):
    """math.isfinite 是 Python 3.2+ 才有的；py2.7 用 isnan/isinf 组合。"""
    return not (math.isnan(value) or math.isinf(value))


def _read_text(path):
    handle = io.open(path, "r", encoding="utf-8")
    try:
        return handle.read()
    finally:
        handle.close()


def _read_bytes(path):
    handle = io.open(path, "rb")
    try:
        return handle.read()
    finally:
        handle.close()


def _log_files():
    if not os.path.isdir(LOG_DIR):
        pytest.skip("真实日志目录不存在（可用 BALANCE_CAR_LOG_DIR 覆盖）: {0}".format(LOG_DIR))
    names = sorted(name for name in os.listdir(LOG_DIR) if name.endswith(".log"))
    if not names:
        pytest.skip("目录里没有 *.log: {0}".format(LOG_DIR))
    return [os.path.join(LOG_DIR, name) for name in names]


# ---------------------------------------------------------------------------
# COLUMNS 表本身
# ---------------------------------------------------------------------------
def test_column_tables_are_complete_and_consistent():
    assert len(protocol.D_COLUMNS) == 74, "D 帧必须是 74 个数值列（telemetry.cpp L163）"
    assert len(protocol.G_COLUMNS) == 8, "G 帧必须是 8 个数值列（telemetry.cpp L312）"
    for tag, columns in (("D", protocol.D_COLUMNS), ("G", protocol.G_COLUMNS)):
        assert [column.index for column in columns] == list(range(1, len(columns) + 1)), tag
        names = [column.name for column in columns]
        assert len(names) == len(set(names)), "{0} 帧列名有重复: {1}".format(tag, names)
        for column in columns:
            assert column.scale > 0, column
            assert column.unit, column
    assert protocol.COLUMN_TABLES["D"] is protocol.D_COLUMNS
    assert protocol.COLUMN_TABLES["G"] is protocol.G_COLUMNS


def test_shared_field_names_have_same_scale():
    """D/G 共有字段（位置/速度/倾角/目标角/输出）标度必须一致，否则 odom 会跳变。"""
    d_by_name = {}
    for column in protocol.D_COLUMNS:
        d_by_name[column.name] = column
    for column in protocol.G_COLUMNS:
        if column.name in d_by_name:
            assert column.scale == d_by_name[column.name].scale, column.name


# ---------------------------------------------------------------------------
# 黄金样本：列号 → 物理量
# ---------------------------------------------------------------------------
def test_golden_g_frame():
    frame = protocol.parse_line(GOLDEN_G_LINE, received_at=1234.5)
    assert frame is not None
    assert frame.kind == "G"
    assert frame.is_fast is True
    assert frame.received_at == 1234.5
    assert frame.device_ms == 94246
    assert len(frame.raw) == 8

    values = frame.values
    assert values["vehicle_position"] == pytest.approx(-601.50)
    assert values["vehicle_speed"] == pytest.approx(-11.321)
    assert values["pitch"] == pytest.approx(2.98)
    assert values["target_balance_angle"] == pytest.approx(3.90)
    assert values["final_balance_output"] == pytest.approx(-440.0)
    assert values["manual_forward_requested"] == pytest.approx(0.0)
    assert values["bt_rx_bytes"] == pytest.approx(150.0)

    # 单位换算（Odometry 用）
    assert protocol.position_field_to_mm(-60150) == pytest.approx(-60150 / 1080.0)
    assert protocol.position_field_to_m(-60150) == pytest.approx(-60150 / 1080000.0)
    assert protocol.speed_field_to_mm_s(-11321) == pytest.approx(-11321 * 1.852 / 1000.0)
    assert protocol.speed_field_to_m_s(-11321) == pytest.approx(-11321 * 1.852 / 1e6)
    # 节点实际走“解析后的物理量 → SI”这条路径（防重复缩放）
    assert protocol.position_count_to_m(values["vehicle_position"]) == pytest.approx(
        -60150 / 1080000.0)
    assert protocol.position_count_to_mm(values["vehicle_position"]) == pytest.approx(
        -60150 / 1080.0)
    assert protocol.speed_count_per_50ms_to_m_s(values["vehicle_speed"]) == pytest.approx(
        -11321 * 1.852 / 1e6)
    assert protocol.speed_count_per_50ms_to_mm_s(values["vehicle_speed"]) == pytest.approx(
        -11321 * 1.852 / 1000.0)
    assert all(_is_finite(value) for value in values.values())


def test_golden_d_frame():
    frame = protocol.parse_line(GOLDEN_D_LINE, received_at=0.0)
    assert frame is not None
    assert frame.kind == "D"
    assert frame.is_fast is False
    assert len(frame.raw) == 74
    assert frame.device_ms == 94496

    values = frame.values
    assert values["pitch"] == pytest.approx(3.64)
    assert values["gyro_pitch_rate"] == pytest.approx(-1.18)          # 列3
    assert values["target_balance_angle"] == pytest.approx(3.41)      # 列4
    assert values["final_balance_output"] == pytest.approx(54.0)      # 列15
    assert values["vehicle_speed"] == pytest.approx(-3.143)           # 列17
    assert values["vehicle_position"] == pytest.approx(-634.50)       # 列23
    assert values["fall_stop_count"] == pytest.approx(0.0)            # 列44
    assert values["outer_loop_authority"] == pytest.approx(1.0)       # 列9
    assert values["manual_control_mode"] == pytest.approx(5.0)        # 列57
    assert values["manual_forward_normal_authority"] == pytest.approx(1.0)  # 列74
    assert protocol.position_count_to_mm(values["vehicle_position"]) == pytest.approx(-58.75)
    assert all(_is_finite(value) for value in values.values())


# ---------------------------------------------------------------------------
# 容错：CRLF / 空行 / 垃圾 / 缺列 / 多余列 / 预留二进制入口
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    "bad_line",
    [
        "",
        "   ",
        "\r\n",
        "G",
        "D",
        "G,",
        "g,94246,-60150,-11321,298,390,-440,0,150",
        "X,1,2,3,4,5,6,7,8",
        "G,1,2,3,4,5,6,7",
        "D,1,2,3",
        "G,1,2,3,4,5,6,7,nan",
        "G,1,2,3,4,5,6,7,",
        "G,1,2,3,4,5,6,7,0x10",
        "x" * (protocol.MAX_LINE_CHARS + 1),
    ],
)
def test_parse_line_rejects_garbage(bad_line):
    assert protocol.parse_line(bad_line, received_at=0.0) is None


def test_parse_line_tolerates_crlf_and_whitespace():
    frame = protocol.parse_line(GOLDEN_G_LINE + "\r\n", received_at=0.0)
    assert frame is not None and frame.device_ms == 94246
    frame = protocol.parse_line("  " + GOLDEN_G_LINE + "  \r", received_at=0.0)
    assert frame is not None and frame.device_ms == 94246


def test_parse_line_rejects_non_string():
    assert protocol.parse_line(None) is None
    assert protocol.parse_line(12345) is None


def test_parse_line_accepts_extra_columns_for_forward_compat():
    """固件以后加列时，老列仍按表解析（多余列只进 raw，不进 values）。"""
    frame = protocol.parse_line(GOLDEN_G_LINE + ",99,123", received_at=0.0)
    assert frame is not None
    assert frame.device_ms == 94246
    assert len(frame.raw) == 10
    assert frame.values["pitch"] == pytest.approx(2.98)
    assert "bt_rx_bytes" in frame.values


def test_parse_lines_skips_bad_lines():
    lines = [GOLDEN_G_LINE, "", "junk", GOLDEN_D_LINE, "\r\n"]
    frames = list(protocol.parse_lines(lines, received_at=7.0))
    assert [frame.kind for frame in frames] == ["G", "D"]
    assert all(frame.received_at == 7.0 for frame in frames)


def test_binary_frame_is_reserved_not_silently_ignored():
    """协议 v1 的入口必须显式失败，不能静默返回 None（否则会被当成坏帧）。"""
    with pytest.raises(NotImplementedError, match="v1"):
        protocol.parse_binary_frame(b"\xa5\x5a\x01")
    # 签名必须还在（R2 实现前的接口契约）；用 func_code 兼容 py2/py3。
    func = protocol.parse_binary_frame
    code = getattr(func, "__code__", None)
    if code is None:
        code = func.func_code
    assert list(code.co_varnames[:code.co_argcount]) == ["frame", "received_at"]


# ---------------------------------------------------------------------------
# 单位换算
# ---------------------------------------------------------------------------
def test_unit_conversions():
    assert protocol.position_field_to_m(1080000) == pytest.approx(1.0)
    assert protocol.position_field_to_m(1080) == pytest.approx(0.001)
    assert protocol.position_field_to_mm(1080) == pytest.approx(1.0)
    assert protocol.speed_field_to_mm_s(1000) == pytest.approx(1.852)
    assert protocol.speed_field_to_m_s(1000) == pytest.approx(0.001852)
    assert protocol.speed_field_to_m_s(0) == 0.0
    assert protocol.position_count_to_m(1.0) == pytest.approx(1.0 / 10800.0)
    assert protocol.position_count_to_m(10800.0) == pytest.approx(1.0)
    assert protocol.position_count_to_mm(10.8) == pytest.approx(1.0)
    assert protocol.speed_count_per_50ms_to_m_s(1.0) == pytest.approx(0.001852)
    assert protocol.speed_count_per_50ms_to_mm_s(1.0) == pytest.approx(1.852)
    assert protocol.position_field_to_m(1080000) == pytest.approx(
        protocol.position_count_to_m(1080000 * 0.01))
    assert protocol.pitch_deg_to_rad(180.0) == pytest.approx(math.pi)


# ---------------------------------------------------------------------------
# cmd_vel → 固件 SP 命令映射（符号是安全关键，必须有测试）
# ---------------------------------------------------------------------------
def test_command_mapping_sign_and_scale():
    # 固件接口：SP>0=后退；ROS cmd_vel +x=前进 → 必须取反。
    assert command.cmd_vel_to_sp(1.0) == pytest.approx(-command.SP_PER_M_S)
    assert command.cmd_vel_to_sp(-1.0) == pytest.approx(command.SP_PER_M_S)
    # 1 count/50ms = 1.852 mm/s = 0.001852 m/s
    assert command.cmd_vel_to_sp(-0.001852) == pytest.approx(1.0)
    assert command.cmd_vel_to_sp(0.0) == 0.0
    # SP_PER_M_S 由 protocol 单位常量推出，不能与 telemetry 标度脱节
    assert command.SP_PER_M_S == pytest.approx(
        1.0 / (protocol.MM_S_PER_COUNT_PER_50MS / 1000.0))
    assert command.CMDV_TO_SP_SIGN == -1.0


def test_command_clamping_and_format():
    assert command.clamp_to_sp(10.0, 8.0) == pytest.approx(-8.0)
    assert command.clamp_to_sp(-10.0, 8.0) == pytest.approx(8.0)
    assert command.clamp_to_sp(0.0, 8.0) == 0.0
    # 固件用 strtof 解析，行尾必须是 \n；零值不能写成 "-0.000"
    assert command.format_sp_command(1.25) == "SP 1.250\n"
    assert command.format_sp_command(-3.5) == "SP -3.500\n"
    assert command.format_sp_command(0.0) == "SP 0.000\n"
    assert command.format_sp_command(-0.0) == "SP 0.000\n"
    assert command.sp_command_for_linear_x(0.001852, 8.0) == "SP -1.000\n"
    assert command.sp_command_for_linear_x(0.0, 8.0) == "SP 0.000\n"
    # max_sp 用绝对值：负数配置不应反向放大
    assert command.clamp_to_sp(1.0, -8.0) == pytest.approx(-8.0)
    assert command.is_sp_zero(0.0) is True
    assert command.is_sp_zero(1e-12) is True
    assert command.is_sp_zero(0.01) is False


def test_estop_command_sequence():
    """~estop 双保险：ST（v0.3+ 完整急停）在前，SP 0（旧固件回退）在后。"""
    assert command.ST_COMMAND == "ST\n"
    st_line, sp_line = command.format_estop_commands()
    assert st_line == "ST\n"
    assert sp_line == "SP 0.000\n"
    assert st_line != sp_line


# ---------------------------------------------------------------------------
# 真实日志回归
# ---------------------------------------------------------------------------
def test_static20_log_exact_frame_counts_and_first_lines():
    """static20.log 是最早的一批真实混合日志；帧数/首行都是回归锚点。"""
    _log_files()
    path = os.path.join(LOG_DIR, "static20.log")
    if not os.path.isfile(path):
        pytest.skip("缺少 {0}".format(path))

    raw_chunks = [chunk for chunk in _read_bytes(path).split(b"\n") if chunk.strip()]
    decoded = [chunk.decode("utf-8", "replace").strip() for chunk in raw_chunks]
    # 日志是 CRLF；parse_line 必须容忍
    assert decoded[0] == GOLDEN_G_LINE, "首行与黄金样本不一致: {0!r}".format(decoded[0])
    assert decoded[1] == GOLDEN_D_LINE, "第二行与黄金样本不一致: {0!r}".format(decoded[1])

    frames = [protocol.parse_line(line) for line in decoded]
    assert all(frame is not None for frame in frames), "存在无法解析的行"
    frames = [frame for frame in frames if frame is not None]
    assert sum(1 for frame in frames if frame.kind == "G") == 80
    assert sum(1 for frame in frames if frame.kind == "D") == 20
    assert len(frames) == 100


def test_real_logs_parse_completely_and_values_are_physical():
    """phaseA 全部日志：每行都解析成功、无 NaN、字段在物理合理区间、ms 单调。"""
    logs = _log_files()
    assert logs
    total_lines = 0
    total_frames = 0
    kind_counts = {"D": 0, "G": 0}
    for path in logs:
        last_ms = {"D": None, "G": None}
        parsed_in_file = 0
        for chunk in _read_bytes(path).split(b"\n"):
            if not chunk.strip():
                continue
            total_lines += 1
            frame = protocol.parse_line(chunk.decode("utf-8", "replace"), received_at=1.0)
            assert frame is not None, "{0}: 无法解析 {1!r}".format(
                os.path.basename(path), chunk[:80])
            total_frames += 1
            parsed_in_file += 1
            kind_counts[frame.kind] += 1

            expected_columns = len(protocol.COLUMN_TABLES[frame.kind])
            assert len(frame.raw) >= expected_columns
            assert all(_is_finite(value) for value in frame.values.values())

            ms = frame.device_ms
            assert isinstance(ms, int)
            if last_ms[frame.kind] is not None:
                assert ms >= last_ms[frame.kind], "{0}: {1} ms 倒退".format(
                    os.path.basename(path), frame.kind)
            last_ms[frame.kind] = ms

            values = frame.values
            assert abs(values["pitch"]) <= 90.0
            assert abs(values["target_balance_angle"]) <= 90.0
            assert abs(values["vehicle_speed"]) <= 100.0
            assert abs(values["final_balance_output"]) <= 3000.0
            assert abs(values["vehicle_position"] / protocol.COUNTS_PER_MM) <= 10000.0
            if frame.kind == "D":
                assert 0.0 <= values["outer_loop_authority"] <= 1.0001
                assert values["fall_stop_count"] >= 0.0

        assert parsed_in_file > 0, "{0}: 没有任何可解析行".format(os.path.basename(path))

    assert total_frames == total_lines
    assert total_frames > 800, "phaseA 日志帧数异常少: {0}".format(total_frames)
    assert kind_counts["D"] > 0 and kind_counts["G"] > 0, kind_counts


# ---------------------------------------------------------------------------
# 源码语法自检：所有 .py 必须能被 Python 3.6 解析（py3.8+ 才有 feature_version 参数）
# ---------------------------------------------------------------------------
def _deliverable_py_files():
    candidates = [
        os.path.join(SRC_DIR, "balance_car_bridge", "__init__.py"),
        os.path.join(SRC_DIR, "balance_car_bridge", "protocol.py"),
        os.path.join(SRC_DIR, "balance_car_bridge", "command.py"),
        os.path.join(SRC_DIR, "balance_car_bridge", "arbitration.py"),
        os.path.join(PKG_ROOT, "scripts", "balance_car_bridge_node.py"),
        os.path.join(PKG_ROOT, "tools", "replay.py"),
        os.path.join(PKG_ROOT, "setup.py"),
    ]
    return [path for path in candidates if os.path.isfile(path)]


def test_deliverable_sources_parse_as_python36():
    if sys.version_info < (3, 8):
        pytest.skip("ast.parse(feature_version=...) 需要 Python 3.8+；请在有 3.8+ 的机器跑本条")
    import ast

    files = _deliverable_py_files()
    assert len(files) >= 5, files
    for path in files:
        source = _read_text(path)
        # 3.7+ 专有语法/特性一律不允许（Melodic 可能在 Python 3.6 上运行）。
        # 注意：文档/注释里**提到**这些词是允许的，这里只拦真正的代码用法。
        assert "from __future__ import annotations" not in source, path
        assert "import dataclass" not in source, path
        assert "@dataclass" not in source, path
        # 真正的 3.7+/3.8+ 语法（含 walrus）由下面的 feature_version=(3,6) 抓；
        # 文档里出现 “:=”/“dataclass” 字样是允许的，不能做文本匹配。
        ast.parse(source, filename=path, feature_version=(3, 6))
