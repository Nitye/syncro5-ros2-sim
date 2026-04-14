cmake_minimum_required(VERSION 3.8)
project(addverb_cobot_sim_hw)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Dependencies ─────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(gz_ros2_control REQUIRED)
find_package(ignition-gazebo6 REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  gz_ros2_control
)

# ── Library ───────────────────────────────────────────────────────────────────
add_library(addverb_cobot_sim_hw SHARED
  src/sim_hw_interface.cpp
)

target_compile_features(addverb_cobot_sim_hw PUBLIC cxx_std_17)

target_include_directories(addverb_cobot_sim_hw PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(addverb_cobot_sim_hw
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

# Link ignition-gazebo6 for ignition/gazebo headers and vtable symbols.
# Link gz_ros2_control-system for GazeboSimSystemInterface typeinfo/vtable.
# LINKER_LANGUAGE workaround: pure virtual initSim means the base vtable entry
# is undefined by design — allow-shlib-undefined lets the linker accept this.
target_link_libraries(addverb_cobot_sim_hw
  ignition-gazebo6::core
  /opt/ros/humble/lib/libgz_ros2_control-system.so
)

target_link_options(addverb_cobot_sim_hw PRIVATE
)

# Register under gz_ros2_control so Ignition's plugin loader finds it
pluginlib_export_plugin_description_file(
  gz_ros2_control
  addverb_cobot_sim_hw_plugin.xml
)

# Also register under hardware_interface for ros2_control resource manager
pluginlib_export_plugin_description_file(
  hardware_interface
  addverb_cobot_sim_hw_plugin.xml
)

# ── Install ───────────────────────────────────────────────────────────────────
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS addverb_cobot_sim_hw
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_include_directories(include)
ament_export_libraries(addverb_cobot_sim_hw)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

ament_package()