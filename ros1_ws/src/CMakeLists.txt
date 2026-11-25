# catkin 工作区顶层 CMakeLists（catkin_init_workspace 生成的标准文件）。
# 有了它，直接在 ros1_ws/ 下执行 `catkin_make` 即可，无需先手工 catkin_init_workspace。
cmake_minimum_required(VERSION 3.0.2)
project(Project)

find_package(catkin REQUIRED)

catkin_workspace()
