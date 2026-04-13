cmake_minimum_required(VERSION 3.8)
project(ares_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
set(Ares_URDF_OUTPUT_DIR ${CMAKE_CURRENT_BINARY_DIR}/urdf)
set(Ares_URDF_OUTPUT ${Ares_URDF_OUTPUT_DIR}/ares.urdf)

# Generate a plain URDF from the top-level xacro so downstream tools can use
# XML output without expanding xacro at runtime.
add_custom_command(
  OUTPUT ${Ares_URDF_OUTPUT}
  COMMAND ${CMAKE_COMMAND} -E make_directory ${Ares_URDF_OUTPUT_DIR}
  COMMAND xacro
          ${CMAKE_CURRENT_SOURCE_DIR}/urdf/ares.urdf.xacro
          -o ${Ares_URDF_OUTPUT}
  DEPENDS
    ${CMAKE_CURRENT_SOURCE_DIR}/urdf/ares.urdf.xacro
    ${CMAKE_CURRENT_SOURCE_DIR}/urdf/ares_core.xacro
    ${CMAKE_CURRENT_SOURCE_DIR}/urdf/center_lidar.xacro
    ${CMAKE_CURRENT_SOURCE_DIR}/urdf/inertial_macros.xacro
    ${CMAKE_CURRENT_SOURCE_DIR}/urdf/imu.xacro
    ${CMAKE_CURRENT_SOURCE_DIR}/urdf/perimeter_sensors.xacro
    ${CMAKE_CURRENT_SOURCE_DIR}/urdf/wheels.xacro
)

add_custom_target(generate_ares_urdf ALL
  DEPENDS ${Ares_URDF_OUTPUT}
)

install(DIRECTORY
  urdf
  DESTINATION share/${PROJECT_NAME}/
)

install(
  FILES ${Ares_URDF_OUTPUT}
  DESTINATION share/${PROJECT_NAME}/urdf
)

ament_package()
