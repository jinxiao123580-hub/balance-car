# catkin_python_setup() 调用本文件：把 src/balance_car_bridge/ 安装成 Python 包。
# 该文件必须同时兼容 Python 2.7（Melodic 默认 rospy）与 Python 3.6。
from distutils.core import setup

from catkin_pkg.python_setup import generate_distutils_setup

setup_args = generate_distutils_setup(
    packages=["balance_car_bridge"],
    package_dir={"": "src"},
    requires=[],
)

setup(**setup_args)
