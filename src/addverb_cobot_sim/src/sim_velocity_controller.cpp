/**
 * @file sim_velocity_controller.cpp
 * @brief Simulation velocity controller.
 *
 * Logic copied from vendor VelocityController with these changes:
 *   - DataValidator replaced with simple per-joint bounds check
 *   - robot_state state interface removed (states_ always empty)
 *   - robot_in_error_ check removed from update() since no state interface
 *   - namespace changed to addverb_cobot_sim
 *
 * Everything else is identical to the vendor implementation:
 *   - realtime buffer pattern
 *   - single-publisher sanity check
 *   - subscriber topic name (~/commands)
 *   - trim to n_dof on subscribe
 */

#include "addverb_cobot_sim/sim_velocity_controller.h"
#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace addverb_cobot_sim
{

    // ── on_init ───────────────────────────────────────────────────────────────
    controller_interface::CallbackReturn SimVelocityController::on_init()
    {
        RCLCPP_INFO(get_node()->get_logger(), "Initializing SimVelocityController");

        try
        {
            // Read command interface names from YAML (e.g. joint1/velocity ... joint6/velocity)
            // states_ is intentionally not read — no robot_state interface in Gazebo
            commands_ = get_node()->get_parameter("commands").as_string_array();
        }
        catch (const std::exception & e)
        {
            RCLCPP_ERROR(get_node()->get_logger(),
                "Exception in SimVelocityController::on_init: %s", e.what());
            return controller_interface::CallbackReturn::ERROR;
        }

        return controller_interface::CallbackReturn::SUCCESS;
    }

    // ── on_configure ─────────────────────────────────────────────────────────
    controller_interface::CallbackReturn SimVelocityController::on_configure(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        return controller_interface::CallbackReturn::SUCCESS;
    }

    // ── on_activate ──────────────────────────────────────────────────────────
    controller_interface::CallbackReturn SimVelocityController::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        try
        {
            // Identical subscriber pattern to vendor VelocityController.
            // Topic: <controller_name>/commands
            // Trims incoming array to n_dof before writing to buffer.
            cmd_subscriber_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
                "~/commands",
                rclcpp::SystemDefaultsQoS(),
                [this](const std::shared_ptr<std_msgs::msg::Float64MultiArray> msg)
                {
                    std_msgs::msg::Float64MultiArray trimmed_msg = *msg;
                    trimmed_msg.data.assign(
                        msg->data.begin(),
                        msg->data.begin() + std::min(
                            static_cast<int>(msg->data.size()), n_dof));
                    cmd_buffer_.writeFromNonRT(trimmed_msg);
                });
        }
        catch (...)
        {
            return controller_interface::CallbackReturn::ERROR;
        }

        resetCmdBuffer_();

        RCLCPP_INFO(get_node()->get_logger(), "SimVelocityController activated");
        return controller_interface::CallbackReturn::SUCCESS;
    }

    // ── on_deactivate ────────────────────────────────────────────────────────
    controller_interface::CallbackReturn SimVelocityController::on_deactivate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        resetCmdBuffer_();

        try
        {
            cmd_subscriber_.reset();
        }
        catch (...)
        {
            return controller_interface::CallbackReturn::ERROR;
        }

        RCLCPP_INFO(get_node()->get_logger(), "SimVelocityController deactivated");
        return controller_interface::CallbackReturn::SUCCESS;
    }

    // ── command_interface_configuration ──────────────────────────────────────
    controller_interface::InterfaceConfiguration
    SimVelocityController::command_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        config.names = commands_;
        return config;
    }

    // ── state_interface_configuration ────────────────────────────────────────
    // Empty — no robot_state interface in simulation. This is the key difference
    // from the vendor controller which claims robot_state/state here.
    controller_interface::InterfaceConfiguration
    SimVelocityController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::NONE;
        return config;
    }

    // ── update ────────────────────────────────────────────────────────────────
    // Identical logic to vendor VelocityController::update() minus the
    // robot_state check (state_interfaces_[0]) which doesn't exist in sim.
    controller_interface::return_type SimVelocityController::update(
        const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
    {
        std::shared_ptr<std_msgs::msg::Float64MultiArray> msg =
            std::make_shared<std_msgs::msg::Float64MultiArray>(*cmd_buffer_.readFromRT());

        if (!sanityChecks_(msg))
        {
            resetCmdBuffer_();
            setZeroCmd_();
            return controller_interface::return_type::OK;
        }

        if (!isValid_(msg))
        {
            RCLCPP_WARN(get_node()->get_logger(),
                "SimVelocityController: invalid command, zeroing.");
            resetCmdBuffer_();
            setZeroCmd_();
            return controller_interface::return_type::OK;
        }

        for (size_t i = 0; i < command_interfaces_.size(); ++i)
        {
            command_interfaces_[i].set_value(msg->data[i]);
        }

        return controller_interface::return_type::OK;
    }

    // ── helpers ───────────────────────────────────────────────────────────────

    void SimVelocityController::resetCmdBuffer_()
    {
        cmd_buffer_.reset();
        std_msgs::msg::Float64MultiArray zero_vel;
        zero_vel.data.resize(command_interfaces_.size(), 0.0);
        cmd_buffer_.writeFromNonRT(zero_vel);
    }

    void SimVelocityController::setZeroCmd_()
    {
        for (auto & iface : command_interfaces_)
        {
            iface.set_value(0.0);
        }
    }

    // Copied from vendor VelocityController::sanityChecks_()
    bool SimVelocityController::sanityChecks_(
        std::shared_ptr<std_msgs::msg::Float64MultiArray> & msg)
    {
        if (msg == nullptr)
        {
            RCLCPP_WARN(get_node()->get_logger(), "Null velocity command received.");
            return false;
        }

        const int n_pub = cmd_subscriber_->get_publisher_count();

        if (!cmd_subscriber_ || n_pub == 0)
        {
            return false;
        }

        if (n_pub > 1)
        {
            RCLCPP_WARN(get_node()->get_logger(),
                "Multiple publishers on ~/commands — stopping controller.");
            return false;
        }

        return true;
    }

    // Replaces DataValidator::validateRequest(velocity_cmd).
    // Checks each joint velocity is within [-vel_maxabs, vel_maxabs].
    bool SimVelocityController::isValid_(
        const std::shared_ptr<std_msgs::msg::Float64MultiArray> & msg)
    {
        if (static_cast<int>(msg->data.size()) < n_dof)
        {
            return false;
        }

        for (int i = 0; i < n_dof; ++i)
        {
            if (msg->data[i] > vel_maxabs || msg->data[i] < vel_minabs)
            {
                RCLCPP_WARN(get_node()->get_logger(),
                    "Joint %d velocity %.3f out of bounds [%.3f, %.3f]",
                    i, msg->data[i], vel_minabs, vel_maxabs);
                return false;
            }
        }

        return true;
    }

} // namespace addverb_cobot_sim

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    addverb_cobot_sim::SimVelocityController,
    controller_interface::ControllerInterface)
