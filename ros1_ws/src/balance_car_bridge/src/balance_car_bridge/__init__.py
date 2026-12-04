# -*- coding: utf-8 -*-
"""balance_car_bridge —— 平衡车串口遥测 ROS 1 桥（Melodic，R1）。

包内模块
--------
* :mod:`balance_car_bridge.protocol` —— 纯标准库解析器（不依赖 ROS，Python 2.7/3.6 通用）
* :mod:`balance_car_bridge.command`  —— cmd_vel → 固件 ``SP`` 命令的纯函数映射

刻意不在 ``__init__`` 里 import 上面任何一个：``protocol``/``command`` 必须能在
没有装 ROS 的宿主 Python（3.6 或 2.7）上被 pytest 直接导入。
"""

__version__ = "0.1.0"
