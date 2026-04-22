cmake_minimum_required(VERSION 3.0.2)
project(serial_comm)

## 添加C++11支持
add_compile_options(-std=c++11)

## 查找Catkin依赖
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  sensor_msgs
  serial
)

## 声明为Catkin包
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES serial_comm
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs sensor_msgs serial
)

## 包含目录
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

## 创建库
add_library(serial_comm
  src/serial_comm.cpp
)

## 创建可执行节点
add_executable(serial_comm_node
  src/serial_comm_node.cpp
)

## 链接库
target_link_libraries(serial_comm
  ${catkin_LIBRARIES}
)

target_link_libraries(serial_comm_node
  serial_comm
  ${catkin_LIBRARIES}
)

# 删除所有add_dependencies行，它们不是必需的
# 在文件末尾添加以下内容

# 虚拟串口模拟器（测试用）
add_executable(virtual_serial
  src/virtual_serial.cpp
)

# 链接必要的库
target_link_libraries(virtual_serial
  pthread
)