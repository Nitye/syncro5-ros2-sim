/**
 * @file sim_effort_controller.cpp
 * @brief Simulation effort controller.
 *
 * Logic copied from vendor EffortController with these changes:
 *   - utility/robot_config_info.h replaced with sim_defs.h
 *   - robot_state state interface removed (states_ always empty)
 *   - robot_state check removed from update()
 *   - namespace changed to addverb_cobot_sim
 *
 * Everything else is identical:
 *   - mutex-protected commanded_effort_ vector
 *   - subscriber topic: <controller_name>/commands
 *   - direct set_value() per joint in update()
 */

#include "addverb_cobot_sim/sim_effort_controller.h"
#include "rclcpp/rclcpp.hpp"

namespace addverb_cobot_sim
{

    // ── on_init ───────────────────────────────────────────────────────────────
    controller_interface::CallbackReturn SimEffortController::on_init()
    {
        try
        {
            commands_ = get_node()->get_parameter("commands").as_string_array();
            // states_ intentionally not read — no robot_state interface in sim
        }
        catch (...)
        {
            RCLCPP_WARN(get_node()->get_logger(),
                "Exception in SimEffortController::on_init");
            return controller_interface::CallbackReturn::ERROR;
        }

        RCLCPP_INFO(get_node()->get_logger(), "SimEffortController initialised");
        return controller_interface::CallbackReturn::SUCCESS;
    }

    // ── on_configure ─────────────────────────────────────────────────────────
    controller_interface::CallbackReturn SimEffortController::on_configure(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        RCLCPP_INFO(get_node()->get_logger(), "SimEffortController configured");
        return controller_interface::CallbackReturn::SUCCESS;
    }

    // ── command_interface_configuration ──────────────────────────────────────
    controller_interface::InterfaceConfiguration
    SimEffortController::command_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        config.names = commands_;
        return config;
    }

    // ── state_interface_configuration ────────────────────────────────────────
    // Empty — no robot_state interface in simulation.
    controller_interface::InterfaceConfiguration
    SimEffortController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::NONE;
        return config;
    }

    // ── on_activate ──────────────────────────────────────────────────────────
    controller_interface::CallbackReturn SimEffortController::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        RCLCPP_INFO(get_node()->get_logger(), "Activating SimEffortController");

        // Identical subscriber pattern to vendor EffortController.
        // Topic: <controller_name>/commands
        effort_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
            std::string(get_node()->get_name()) + "/commands",
            rclcpp::SystemDefaultsQoS(),
            std::bind(&SimEffortController::effort_command_callback_,
                this, std::placeholders::_1));

        commanded_effort_.resize(n_dof, 0.0);

        return controller_interface::CallbackReturn::SUCCESS;
    }

    // ── on_deactivate ────────────────────────────────────────────────────────
    controller_interface::CallbackReturn SimEffortController::on_deactivate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        RCLCPP_INFO(get_node()->get_logger(), "SimEffortController deactivated");
        return controller_interface::CallbackReturn::SUCCESS;
    }

    // ── update ────────────────────────────────────────────────────────────────
    // Identical to vendor EffortController::update() minus the robot_state check.
    controller_interface::return_type SimEffortController::update(
        const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
    {
        std::lock_guard<std::mutex> lock(effort_mutex_);

        for (int i = 0; i < n_dof; ++i)
        {
            command_interfaces_[i].set_value(commanded_effort_[i]);
        }

        return controller_interface::return_type::OK;
    }

    // ── subscriber callback ───────────────────────────────────────────────────
    // Identical to vendor EffortController::effort_command_callback_()
    void SimEffortController::effort_command_callback_(
        const std_msgs::msg::Float64MultiArray::SharedPtr msg)
    {
        std::lock_guard<std::mutex> lock(effort_mutex_);
        for (int i = 0; i < n_dof; ++i)
        {
            commanded_effort_[i] = msg->data[i];
        }
    }

} // namespace addverb_cobot_sim

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    addverb_cobot_sim::SimEffortController,
    controller_interface::ControllerInterface)
