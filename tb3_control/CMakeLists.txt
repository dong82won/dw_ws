cmake_minimum_required(VERSION 3.8)
project(tb3_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclpy REQUIRED)
find_package(controller_manager REQUIRED)
find_package(diff_drive_controller REQUIRED)
find_package(joint_state_broadcaster REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(robot_localization REQUIRED)
find_package(tb3_description REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(joy REQUIRED)
find_package(xacro REQUIRED)
find_package(robot_state_publisher REQUIRED)

#find_package(tb3_hardware REQUIRED)
find_package(opencr_hardware REQUIRED)


# 2. config, launch, rviz 디렉토리 공유 폴더 설치 규칙
install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

# ★ [추가] 파이썬 스크립트를 lib/tb3_control 디렉토리에 실행 파일 형태로 설치
install(
  PROGRAMS
  scripts/custom_joy_teleop_v2.py
  # scripts/system_status_node.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
