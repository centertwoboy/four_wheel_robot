cmake_minimum_required(VERSION 3.8)
project(four_wheeled_leg_chassis)

# Default to C11
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 11)
endif()

set(ETHERLAB_DIR /usr/local/etherlab)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

find_library(ETHERCAT_LIB ethercat HINTS ${ETHERLAB_DIR}/lib)

include_directories(
  ${ETHERLAB_DIR}/include
)

# Find dependencies 查找依赖项
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

# Add executable 添加可执行文件
add_executable(four_wheeled_leg_chassis
  src/four_wheeled_leg_chassis.cpp
  src/cJSON.c
)

ament_target_dependencies(four_wheeled_leg_chassis rclcpp trajectory_msgs sensor_msgs)

# Link libraries 链接库
target_include_directories(four_wheeled_leg_chassis PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
  
target_link_libraries(four_wheeled_leg_chassis
 ${ETHERCAT_LIB}
)


add_executable(four_wheeled_leg_chassis_0509
  src/four_wheeled_leg_chassis_0509.cpp
  src/cJSON.c
)

ament_target_dependencies(four_wheeled_leg_chassis_0509 rclcpp trajectory_msgs sensor_msgs)

# Link libraries 链接库
target_include_directories(four_wheeled_leg_chassis_0509 PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
  
target_link_libraries(four_wheeled_leg_chassis_0509
 ${ETHERCAT_LIB}
)

# Install
# 安装 Python 节点
install(PROGRAMS
  script/test/four_wheel_trajectory_node.py
  script/test/joy_to_twist_X.py
  DESTINATION lib/${PROJECT_NAME}
)

# 安装 Python 节点脚本（必须可执行）
install(
  DIRECTORY
    script/
  DESTINATION lib/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)


# 安装 C++ 可执行
install(TARGETS four_wheeled_leg_chassis 
  DESTINATION lib/${PROJECT_NAME})

install(TARGETS four_wheeled_leg_chassis_0509 
  DESTINATION lib/${PROJECT_NAME})

# 安装 launch 文件
install(DIRECTORY launch
DESTINATION share/${PROJECT_NAME}/
)

ament_package()