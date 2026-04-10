/**
 * @file sim_velocity_controller.h
 * @brief Simulation velocity controller.
 *        Reuses vendor VelocityController logic with two changes:
 *          1. No dependency on utility/data_validator — replaced with
 *             a simple inline bounds check using sim_defs.h limits.
 *          2. No robot_state state interface — states_ is always empty
 *             so state_interfaces_[0] is never accessed in update().
 */

#ifndef SIM_VELOCITY_CONTROLLER_H_
#define SIM_VELOCITY_CONTROLLER_H_

#include <memory>
#include <string>
#include <vector>
#include <atomic>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

#include "addverb_cobot_sim/sim_defs.h"

namespace addverb_cobot_sim
{
    class SimVelocityController : public controller_interface::ControllerInterface
    {
    public:
        /// @brief claim command interfaces (joint*/velocity)
        controller_interface::InterfaceConfiguration command_interface_configuration() const override;

        /// @brief no state interfaces needed in simulation
        controller_interface::InterfaceConfiguration state_interface_configuration() const override;

        /// @brief write velocity commands to command interfaces each cycle
        controller_interface::return_type update(
            const rclcpp::Time & time,
            const rclcpp::Duration & period) override;

        CallbackReturn on_init() override;
        CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
        CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
        CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;

    private:
        /// @brief subscriber for incoming velocity commands
        rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_subscriber_;

        /// @brief realtime-safe command buffer (same pattern as vendor controller)
        realtime_tools::RealtimeBuffer<std_msgs::msg::Float64MultiArray> cmd_buffer_;

        /// @brief command interface names loaded from YAML
        std::vector<std::string> commands_;

        /// @brief reset buffer to all-zero velocity
        void resetCmdBuffer_();

        /// @brief set all command interfaces to zero
        void setZeroCmd_();

        /// @brief basic sanity checks on incoming message
        bool sanityChecks_(std::shared_ptr<std_msgs::msg::Float64MultiArray> & msg);

        /// @brief bounds check replacing data_validator (no SDK dep)
        bool isValid_(const std::shared_ptr<std_msgs::msg::Float64MultiArray> & msg);
    };

} // namespace addverb_cobot_sim

#endif // SIM_VELOCITY_CONTROLLER_H_
