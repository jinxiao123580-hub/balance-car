# -*- coding: utf-8 -*-
"""pytest：``command.validate_raw_command`` 的只读接口策略（raw 参数通道）。

本文件**不依赖 ROS、不依赖 pyserial、不开串口**，纯 Python 即可运行；
代码兼容 Python 2.7（Melodic 官方 rospy）与 Python 3.6+：:

    python -m pytest test/test_raw_command.py -v      # py2.7 / py3 均可

策略来源（命令接口层最小修正）：
``~enable_raw_cmd`` 默认 false；启用后还必须在“已接管”状态（由
``arbitration.ControlArbiter.check_raw`` 判定）。raw 通道**只允许只读查询**
``?`` / ``!``；一切写参数、存 flash、``SP``/``ST`` 命令都返回固定原因
``read-only interface``，节点广播 ``REJECT: read-only interface`` 且不写串口。
"""

import os
import sys

import pytest

PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC_DIR = os.path.join(PKG_ROOT, "src")
if SRC_DIR not in sys.path:
    sys.path.insert(0, SRC_DIR)

from balance_car_bridge import command  # noqa: E402

READ_ONLY = command.READ_ONLY_REJECT_REASON


# ---------------------------------------------------------------------------
# 允许矩阵：只有只读查询
# ---------------------------------------------------------------------------
@pytest.mark.parametrize("line", ["?", "!", "  ?  ", " ?", "! "])
def test_validate_raw_command_accepts_read_only_queries(line):
    ok, reason = command.validate_raw_command(line)
    assert ok is True, "{0!r} 应通过，实际拒绝：{1}".format(line, reason)
    assert reason == ""


# ---------------------------------------------------------------------------
# 写命令拒绝矩阵：单字母参数 / 两字母 / 整词 / SP / ST
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    "line",
    [
        "O 3.0", "P 600", "D 2", "K 0.1", "X 0.02", "I 0", "N 0.8", "M 0.5", "Y 1",
        "Z 1", "L 10000", "S 1", "R 1", "B 1", "H 1", "W 1", "J 1", "E 1", "F 1",
        "G 1", "T 1", "U 1",
        "MS 30", "SV 0.1", "EG 0.05",
        "SAVE", "LOAD", "DEF",
        "SP 5", "ST",
        "o 1.5",          # 小写同样拦
        "save",           # 整词大小写同样拦
        "FOO 1",          # 未知字母命令也按只读接口拒绝
    ],
)
def test_validate_raw_command_rejects_every_write_command(line):
    ok, reason = command.validate_raw_command(line)
    assert ok is False, "{0!r} 必须被拒绝".format(line)
    assert reason == READ_ONLY, "原因应为固定 {0!r}，实际 {1!r}".format(READ_ONLY, reason)


def test_all_22_single_letter_commands_are_rejected():
    """固件 22 项单字母参数一个都不能从 raw 通道写。"""
    letters = "PDOZLSRFGTUKINWJEBHXYM"
    assert len(letters) == 22
    assert len(set(letters)) == 22
    for letter in letters:
        ok, reason = command.validate_raw_command("{0} 1.5".format(letter))
        assert ok is False
        assert reason == READ_ONLY


def test_whitelist_is_query_only():
    assert command.RAW_QUERY_COMMANDS == ("?", "!")
    assert command.READ_ONLY_REJECT_REASON == "read-only interface"
    assert command.RAW_COMMAND_MAX_LEN == 32


# ---------------------------------------------------------------------------
# 结构性问题：仍然单独给出原因
# ---------------------------------------------------------------------------
@pytest.mark.parametrize(
    "line, needle",
    [
        ("", "空"),
        ("   ", "空"),
        ("O 3.0\n", "换行"),
        ("O 3.0\r\n", "换行"),
        ("O 3.0\x00", "控制字符"),
        ("O\t3.0", "控制字符"),
        (u"O \u4e09.0", "非 ASCII"),   # 全角数字
        ("O " + "1" * 31, "过长"),      # 33 字符 > 32
        ("1 2", "非法前缀"),
        ("? 3", "非法前缀"),
        (None, "None"),
        (12345, "类型非法"),
    ],
)
def test_validate_raw_command_rejects_malformed(line, needle):
    ok, reason = command.validate_raw_command(line)
    assert ok is False, "{0!r} 应被拒绝".format(line)
    assert needle in reason, "reason 应包含 {0!r}，实际：{1!r}".format(needle, reason)


def test_validate_returns_tuple_of_bool_and_str():
    ok, reason = command.validate_raw_command("?")
    assert isinstance(ok, bool)
    assert isinstance(reason, type(""))
    bad_ok, bad_reason = command.validate_raw_command("O 3.0")
    assert bad_ok is False
    assert bad_reason  # 原因必须非空，可直接进日志/REJECT


def test_length_boundary_is_32_chars():
    """长度边界：32 字符以内才进语法校验，33 字符一律以“过长”拒绝。"""
    assert command.RAW_COMMAND_MAX_LEN == 32
    ok, reason = command.validate_raw_command("O " + "1" * 31)  # 33 字符
    assert ok is False and "过长" in reason
