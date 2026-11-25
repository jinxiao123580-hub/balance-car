cmake_minimum_required(VERSION 3.0.2)
project(balance_car_bridge)

## ROS 1 Melodic / catkin。
##
## 构建：
##   cd ros1_ws && catkin_make            # Melodic 默认 Python 2.7
##   # 或（已具备 Python 3 版 rospy 时，见 README「解释器选择」）
##   cd ros1_ws && catkin_make -DPYTHON_EXECUTABLE=/usr/bin/python3
##
## 本包没有 C++ 代码；catkin_python_setup() 把 src/balance_car_bridge/ 安装成
## Python 包（protocol / command 纯标准库模块），catkin_install_python() 安装节点脚本。

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_srvs
  tf2_ros
)

catkin_python_setup()

catkin_package()

catkin_install_python(PROGRAMS
  scripts/balance_car_bridge_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

# 回放工具随包安装，便于无车自测：
#   python3 $(rospack find balance_car_bridge)/tools/replay.py --file <log> --dry-run
install(DIRECTORY tools
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  USE_SOURCE_PERMISSIONS
  PATTERN "*.pyc" EXCLUDE
)

## 测试说明：解析器与命令映射是纯 Python（不依赖 ROS 运行时），因此不挂 catkin 测试，
## 手动执行即可（宿主机 py2.7 / py3.6 二选一）：
##   cd src/balance_car_bridge && python3 -m pytest test/test_protocol.py -v
##   cd src/balance_car_bridge && python  -m pytest test/test_protocol.py -v
