#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""把录制的 D/G 遥测文本按速率回放进 balance_car_bridge（无车自测，不需要单片机）。

原理
----
节点支持 ``~input_topic`` 参数：非空时不打开串口，改为订阅该话题上的
``std_msgs/String``，每条消息 = 一行原始遥测文本，然后走**和实车完全相同**的
解析 → 发布管线。本脚本就是那个“伪串口”：

::

    [本脚本] --std_msgs/String(每行)--> /balance_car/replay_lines
                                                 |
                                  [balance_car_bridge] --> /imu /odom /tf /state

两种用法
--------
1. **真回放（需要 rospy）**——节点和本脚本同一 ROS master：

   .. code-block:: bash

       # 终端 A：节点走回放模式
       roslaunch balance_car_bridge bridge.launch input_topic:=/balance_car/replay_lines
       # 终端 B：回放真实日志（rate 单位 = 行/秒；真机节奏约 5：D 1Hz + G 4Hz）
       python tools/replay.py --file docs/validation/analysis/20261123-phaseA/static20.log --rate 5

2. **宿主离线自检（不需要 ROS，Python 2.7/3.6 都能跑）**——只解析、不发布：

   .. code-block:: bash

       python3 tools/replay.py --file <log> --dry-run
       python  tools/replay.py --file <log> --dry-run   # 只有 py2 rospy 的机器

参数
----
``--rate`` 的单位是**行/秒**，不是帧/秒。真机节奏约 5 行/秒（D 1Hz + G 4Hz），
所以想复现真机节奏用 ``--rate 5``；``--rate 4`` 也能用，只是整体慢 20%。

退出码：0=正常；1=有行解析失败（仅 dry-run）；2=参数/文件/依赖错误。
"""

import argparse
import io
import os
import sys

DEFAULT_TOPIC = "/balance_car/replay_lines"


def _load_protocol():
    """找到协议模块：已安装包 → 直接 import；源码树 → 加 ../src 再 import。"""
    try:
        from balance_car_bridge import protocol
        return protocol
    except ImportError:
        pkg_root = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
        src_dir = os.path.join(pkg_root, "src")
        if src_dir not in sys.path:
            sys.path.insert(0, src_dir)
        try:
            from balance_car_bridge import protocol
            return protocol
        except ImportError:
            return None


def load_lines(path):
    """读日志：跳过空行、去掉 CRLF/首尾空白；返回原始行列表（不做解析）。"""
    lines = []
    handle = io.open(path, "r", encoding="utf-8", errors="replace")
    try:
        for raw in handle:
            line = raw.strip()
            if line:
                lines.append(line)
    finally:
        handle.close()
    return lines


def dry_run(lines):
    """宿主离线自检：逐行解析并统计 D/G/坏行，不依赖 ROS。"""
    protocol = _load_protocol()
    counts = {"D": 0, "G": 0, "bad": 0}
    if protocol is None:
        print("[replay] 找不到 balance_car_bridge.protocol：只统计行数，不做解析校验")
        print("[replay] 非空行数: {0}".format(len(lines)))
        return 0
    for index, line in enumerate(lines, 1):
        frame = protocol.parse_line(line)
        if frame is None:
            counts["bad"] += 1
            if counts["bad"] <= 5:
                print("[replay] 第 {0} 行解析失败: {1!r}".format(index, line[:100]))
        else:
            counts[frame.kind] += 1
    total = counts["D"] + counts["G"] + counts["bad"]
    print("[replay] dry-run 解析完成：{0} 行（D={1} G={2} 坏行={3}）".format(
        total, counts["D"], counts["G"], counts["bad"]))
    return 0 if counts["bad"] == 0 and total > 0 else 1


def run_ros(lines, rate_hz, topic, loop):
    """真回放：按固定速率把日志行发布到 ROS 话题。"""
    import rospy
    from std_msgs.msg import String

    rospy.init_node("balance_car_replay", anonymous=True)
    publisher = rospy.Publisher(topic, String, queue_size=100)
    rate = rospy.Rate(rate_hz)
    total = len(lines)
    rospy.loginfo("回放 %d 行 @ %.2f 行/s -> %s（loop=%s）", total, rate_hz, topic, loop)
    while not rospy.is_shutdown():
        for index, line in enumerate(lines, 1):
            if rospy.is_shutdown():
                break
            publisher.publish(String(data=line))
            if index % 50 == 0 or index == total:
                rospy.loginfo("回放 %d/%d 行", index, total)
            rate.sleep()
        if not loop:
            break
    rospy.loginfo("回放结束（%d 行）；节点会继续运行，Ctrl-C 退出", total)
    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="把录制的 D/G 遥测日志按速率回放进 balance_car_bridge（无车自测）")
    parser.add_argument("--file", required=True,
                        help="D/G 混合或单帧文本日志路径，例如 "
                             "docs/validation/analysis/20261123-phaseA/static20.log")
    parser.add_argument("--rate", type=float, default=5.0,
                        help="回放速率，单位 行/秒（真机节奏约 5：D 1Hz + G 4Hz）；默认 5")
    parser.add_argument("--topic", default=DEFAULT_TOPIC,
                        help="发布话题（必须与节点 ~input_topic 一致）；默认 " + DEFAULT_TOPIC)
    parser.add_argument("--loop", action="store_true", help="循环回放（长时间压测/看波形）")
    parser.add_argument("--dry-run", action="store_true",
                        help="不连 ROS，只解析日志做离线自检（宿主 py2.7/py3.6 都可用）")
    args = parser.parse_args(argv)

    if not os.path.isfile(args.file):
        print("[replay] 文件不存在: {0}".format(args.file))
        return 2
    try:
        lines = load_lines(args.file)
    except OSError as exc:
        print("[replay] 读取失败: {0}".format(exc))
        return 2
    if not lines:
        print("[replay] 文件里没有非空行: {0}".format(args.file))
        return 2
    if args.rate <= 0.0:
        print("[replay] --rate 必须 > 0，收到 {0}".format(args.rate))
        return 2

    if args.dry_run:
        return dry_run(lines)

    try:
        import rospy  # noqa: F401  (仅检测可用性)
    except ImportError:
        print("[replay] 当前解释器没有 rospy：可加 --dry-run 做离线自检；"
              "或换到 ROS 环境执行本脚本")
        return 2
    return run_ros(lines, args.rate, args.topic, args.loop)


if __name__ == "__main__":
    raise SystemExit(main())
