cmake_minimum_required(VERSION 3.8)
project(tb3_gazebo)

find_package(ament_cmake REQUIRED)

install(DIRECTORY worlds models launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/stop_sim.sh
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
