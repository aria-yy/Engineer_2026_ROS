cmake_minimum_required(VERSION 3.8)
project(hj_arm_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# 1. 生成自定义消息
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CustomData.msg"
  "msg/TcInfo.msg"
  DEPENDENCIES geometry_msgs
)

# 2. 安装 Python 脚本

install(PROGRAMS
      scripts/serial_servo.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME serial_servo
)

install(PROGRAMS
    scripts/servo_joint_state.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME servo_joint_state
)

install(PROGRAMS
      scripts/serial_dm.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME serial_dm
)

# 3. 安装 launch 和 config 文件夹
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# 4. udev 规则与安装脚本（减轻 USB 串口断开，需用户 sudo 安装）
install(DIRECTORY udev
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

ament_package()