/**
 * @file sim_effort_controller.h
 * @brief Simulation effort controller.
 *        Reuses vendor EffortController logic with two changes:
 *          1. No dependency on utility/robot_config_info — uses sim_defs.h.
 *          2. No robot_state state interface — states_ is always empty
 *             so state_interfaces_[0] is never accessed in update().
 */

#ifndef SIM_EFFORT_CONTROLLER_H_
#define SIM_EFFORT_CONTROLLER_H_

#include <memory>
#include <string>
#include <vector>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "controller_interface/controller_interface.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include "addverb_cobot_sim/sim_defs.h"

namespace addverb_cobot_sim
{
    class SimEffortController : public controller_interface::ControllerInterface
    {
    public:
        /// @brief claim command interfaces (joint*/effort)
        controller_interface::InterfaceConfiguration command_interface_configuration() const override;

        /// @brief no state interfaces needed in simulation
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;

        /// @brief write effort commands to command interfaces each cycle
        controller_interface::return_type update(
            const rclcpp::Time & time,
            const rclcpp::Duration & period) override;

        CallbackReturn on_init() override;
        CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
        CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    private:
        /// @brief subscriber for incoming effort commands
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr effort_subscriber_;

        /// @brief latest commanded joint efforts
        std::vector<double> commanded_effort_;

        /// @brief command interface names loaded from YAML
        std::vector<std::string> commands_;

        /// @brief protects commanded_effort_ between subscriber and update()
        std::mutex effort_mutex_;

        /// @brief subscriber callback
        void effort_command_callback_(
            const std_msgs::msg::Float64MultiArray::SharedPtr msg);
    };

} // namespace addverb_cobot_sim

#endif // SIM_EFFORT_CONTROLLER_H_
