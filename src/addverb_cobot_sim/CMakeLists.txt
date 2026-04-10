cmake_minimum_required(VERSION 3.8)
project(addverb_cobot_sim)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# ── Dependencies ──────────────────────────────────────────────────────────────
find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(std_msgs REQUIRED)

set(THIS_PACKAGE_INCLUDE_DEPENDS
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)

# ── Sim controllers library ───────────────────────────────────────────────────
# Single library containing SimVelocityController + SimEffortController.
# No dependency on utility or addverb_cobot_hardware — builds on any machine.
add_library(addverb_cobot_sim_controllers SHARED
  src/sim_velocity_controller.cpp
  src/sim_effort_controller.cpp
)

target_compile_features(addverb_cobot_sim_controllers PUBLIC cxx_std_17)

target_include_directories(addverb_cobot_sim_controllers PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

ament_target_dependencies(addverb_cobot_sim_controllers
  ${THIS_PACKAGE_INCLUDE_DEPENDS}
)

# Register plugin so controller_manager can find and load via pluginlib
pluginlib_export_plugin_description_file(
  controller_interface
  addverb_cobot_sim_controllers_plugin.xml
)

# ── Install ───────────────────────────────────────────────────────────────────
install(
  DIRECTORY include/
  DESTINATION include
)

install(
  TARGETS addverb_cobot_sim_controllers
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# ── Export ────────────────────────────────────────────────────────────────────
ament_export_include_directories(include)
ament_export_libraries(addverb_cobot_sim_controllers)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})

ament_package()
