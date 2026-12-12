cmake_minimum_required(VERSION 3.8)
project(tb3_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED) # ★ 추가
find_package(std_srvs REQUIRED)

find_package(diagnostic_msgs REQUIRED)

# 하드웨어 인터페이스 공유 라이브러리 생성
add_library(${PROJECT_NAME} SHARED
  src/tb3_hardware_interface.cpp
  src/tb3_serial.cpp
)

# 인클루드 디렉토리 및 타겟 의존성 설정
target_include_directories(${PROJECT_NAME} PRIVATE include)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
                            rclcpp
                            hardware_interface
                            pluginlib
                            std_msgs
                            std_srvs
                            diagnostic_msgs
)

# ★ 핵심: pluginlib에 tb3_hardware.xml 등록
pluginlib_export_plugin_description_file(hardware_interface tb3_hardware.xml)

# 설치 경로 지정
install(
  TARGETS ${PROJECT_NAME}
  DESTINATION lib
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES tb3_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(rclcpp hardware_interface pluginlib)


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
