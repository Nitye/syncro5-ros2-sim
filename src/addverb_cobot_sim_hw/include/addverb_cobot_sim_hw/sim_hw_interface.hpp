#ifndef ADDVERB_COBOT_SIM_HW__SIM_HW_INTERFACE_HPP_
#define ADDVERB_COBOT_SIM_HW__SIM_HW_INTERFACE_HPP_

#include <map>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

#include "gz_ros2_control/gz_system.hpp"

namespace addverb_cobot_sim_hw
{

class SimHWInterface : public gz_ros2_control::GazeboSimSystem
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(SimHWInterface)

  // ── Only pure virtual in GazeboSimSystemInterface ──────────────────────────
  bool initSim(
    rclcpp::Node::SharedPtr & model_nh,
    std::map<std::string, sim::Entity> & joints,
    const hardware_interface::HardwareInfo & hardware_info,
    sim::EntityComponentManager & _ecm,
    int & update_rate) override;

  // ── SystemInterface overrides ────────────────────────────────────────────
  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  // Always 0.0 = RobotState::eBase — vendor controllers treat this as non-error
  double robot_state_value_{0.0};
};

}  // namespace addverb_cobot_sim_hw

#endif  // ADDVERB_COBOT_SIM_HW__SIM_HW_INTERFACE_HPP_