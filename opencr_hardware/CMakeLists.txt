cmake_minimum_required(VERSION 3.8)
project(opencr_hardware)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# 🚀 [추가 1] diagnostic_msgs 패키지 탐색
find_package(diagnostic_msgs REQUIRED)
# 🚀 [추가 1] std_srvs 패키지 탐색
find_package(std_srvs REQUIRED)
# opencr_serial.hpp가 Boost.Asio를 사용하므로 명시적으로 탐색 (기존에는 누락되어 있었음)
find_package(Boost REQUIRED)

# 헤더 디렉터리 지정
include_directories(include)

# 1. 하드웨어 인터페이스 C++ 공유 라이브러리 빌드
add_library(${PROJECT_NAME} SHARED
  src/opencr_hardware_interface.cpp
  src/opencr_serial.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_include_directories(${PROJECT_NAME} PUBLIC ${Boost_INCLUDE_DIRS})

# 🚀 [추가 2] 타깃 라이브러리에 sensor_msgs 및 diagnostic_msgs 연결
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  hardware_interface
  pluginlib
  rclcpp_lifecycle
  std_msgs
  sensor_msgs
  diagnostic_msgs
  std_srvs
)

# 2. pluginlib에 플러그인 설명 파일 내보내기 (핵심)
pluginlib_export_plugin_description_file(hardware_interface opencr_hardware.xml)

# 3. 타겟 라이브러리 및 헤더 파일 설치 경로 설정
install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(
  FILES opencr_hardware.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  sensor_msgs
  diagnostic_msgs
  std_srvs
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
