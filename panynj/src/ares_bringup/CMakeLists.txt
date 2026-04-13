cmake_minimum_required(VERSION 3.8)
project(ares_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

install(PROGRAMS
  scripts/install_multi_lidar_udev_rules.sh
  DESTINATION share/${PROJECT_NAME}/scripts
)

install(FILES
  scripts/README.md
  DESTINATION share/${PROJECT_NAME}/scripts
)

ament_package()
