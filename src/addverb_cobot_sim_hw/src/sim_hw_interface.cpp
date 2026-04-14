#include "addverb_cobot_sim_hw/sim_hw_interface.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace addverb_cobot_sim_hw
{

// ── on_init ────────────────────────────────────────────────────────────────
hardware_interface::CallbackReturn SimHWInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (GazeboSimSystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  RCLCPP_INFO(rclcpp::get_logger("SimHWInterface"), "on_init OK");
  return hardware_interface::CallbackReturn::SUCCESS;
}

// ── initSim ────────────────────────────────────────────────────────────────
// This is the ONLY pure virtual in GazeboSimSystemInterface.
// We call the parent to set up all Gazebo joint handles via the ECM,
// then our extra robot_state/state interface is appended in export_state_interfaces().
bool SimHWInterface::initSim(
  rclcpp::Node::SharedPtr & model_nh,
  std::map<std::string, sim::Entity> & joints,
  const hardware_interface::HardwareInfo & hardware_info,
  sim::EntityComponentManager & _ecm,
  int & update_rate)
{
  // GazeboSimSystem::initSim is CONCRETE — this call is valid
  bool ok = GazeboSimSystem::initSim(model_nh, joints, hardware_info, _ecm, update_rate);
  if (!ok) {
    RCLCPP_ERROR(rclcpp::get_logger("SimHWInterface"), "Parent initSim failed");
    return false;
  }
  RCLCPP_INFO(rclcpp::get_logger("SimHWInterface"), "SimHWInterface initSim OK");
  return true;
} 

// ── export_state_interfaces ────────────────────────────────────────────────
// Parent exports joint state interfaces (position, velocity, effort).
// We append robot_state/state = 0.0 so vendor controllers can claim it.
std::vector<hardware_interface::StateInterface>
SimHWInterface::export_state_interfaces()
{
  auto interfaces = GazeboSimSystemInterface::export_state_interfaces();

  // Vendor VelocityController: states_[0] == robot_state/state
  // Vendor EffortController:   states_[0] == robot_state/state
  // 0.0 == RobotState::eBase — not eError(2.0), so commands pass through.
  interfaces.emplace_back(
    hardware_interface::StateInterface("robot_state", "state", &robot_state_value_));

  RCLCPP_INFO(rclcpp::get_logger("SimHWInterface"),
    "Exported %zu state interfaces (includes robot_state/state mock)",
    interfaces.size());

  return interfaces;
}

// ── export_command_interfaces ──────────────────────────────────────────────
std::vector<hardware_interface::CommandInterface>
SimHWInterface::export_command_interfaces()
{
  return GazeboSimSystemInterface::export_command_interfaces();
}

// ── read / write ───────────────────────────────────────────────────────────
hardware_interface::return_type SimHWInterface::read(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  return GazeboSimSystemInterface::read(time, period);
}

hardware_interface::return_type SimHWInterface::write(
  const rclcpp::Time & time, const rclcpp::Duration & period)
{
  return GazeboSimSystemInterface::write(time, period);
}

}  // namespace addverb_cobot_sim_hw

PLUGINLIB_EXPORT_CLASS(
  addverb_cobot_sim_hw::SimHWInterface,
  gz_ros2_control::GazeboSimSystemInterface)