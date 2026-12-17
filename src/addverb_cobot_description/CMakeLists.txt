cmake_minimum_required(VERSION 3.8)
project(addverb_cobot_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(gz_ros2_control REQUIRED)

# Library directory containing the gz_ros2_control-system Gazebo plugin
get_filename_component(GZ_ROS2_CONTROL_LIB_DIR "${gz_ros2_control_DIR}/../../../lib" ABSOLUTE)

# Environment hook: sourcing install/setup.bash lets Ignition Gazebo find this
# package's meshes (package:// URIs) and the gz_ros2_control system plugin.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/${PROJECT_NAME}.dsv.in")

install(
  DIRECTORY launch urdf meshes rviz config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
