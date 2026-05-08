#include "addverb_cobot_controllers/ptp_tcp_controller.h"

namespace addverb_cobot_controllers
{

    /**
     * @brief Initializes the PTPTCPController.
     *
     * SIM NOTE: "states" key is optional — omit it from the YAML to run in Gazebo
     * without robot_state/state and TransferState interfaces.
     */
    controller_interface::CallbackReturn PTPTCPController::on_init()
    {
        try
        {
            data_validator_ = std::make_unique<addverb_cobot::DataValidator>(get_node()->get_logger());
            commands_ = get_node()->get_parameter("commands").as_string_array();
            // states is optional in sim.
            if (get_node()->has_parameter("states")) {
                states_ = get_node()->get_parameter("states").as_string_array();
            } else {
                states_ = {};
            }
        }
        catch (...)
        {
            RCLCPP_WARN(get_node()->get_logger(), "EXCEPTION raised in initialising ptp_tcp_controller");
            return controller_interface::CallbackReturn::ERROR;
        }
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn PTPTCPController::on_configure(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn PTPTCPController::on_activate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        try
        {
            server_ = rclcpp_action::create_server<FollowCartesianTrajectory>(
                this->get_node(),
                std::string(get_node()->get_name()) + "/follow_cartesian_trajectory",
                std::bind(&PTPTCPController::handleGoal_, this, std::placeholders::_1, std::placeholders::_2),
                std::bind(&PTPTCPController::handleCancel_, this, std::placeholders::_1),
                std::bind(&PTPTCPController::handleAccepted_, this, std::placeholders::_1));
        }
        catch (...)
        {
            RCLCPP_INFO(get_node()->get_logger(), "EXCEPTION raised in configuring ptp_tcp_controller");
            return controller_interface::CallbackReturn::ERROR;
        }

        RCLCPP_INFO(get_node()->get_logger(), "activate successful");
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::CallbackReturn PTPTCPController::on_deactivate(
        const rclcpp_lifecycle::State & /*previous_state*/)
    {
        try
        {
            server_.reset();
            goal_handle_ = nullptr;

            {
                std::lock_guard<std::mutex> g(traj_update_mutex_);
                has_new_goal_ = false;
            }
        }
        catch (...)
        {
            return controller_interface::CallbackReturn::ERROR;
        }

        RCLCPP_INFO(get_node()->get_logger(), "deactivate successful");
        return controller_interface::CallbackReturn::SUCCESS;
    }

    controller_interface::InterfaceConfiguration PTPTCPController::command_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        config.names = commands_;
        return config;
    }

    controller_interface::InterfaceConfiguration PTPTCPController::state_interface_configuration() const
    {
        controller_interface::InterfaceConfiguration config;
        config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
        config.names = states_;
        return config;
    }

    /**
     * @brief update the goal to hardware interface.
     *
     * SIM NOTE: On real HW, state_interfaces_[6] = TransferState, state_interfaces_[7] = robot_state.
     * In sim those interfaces don't exist so we:
     *   - Skip the robot_state/error check (guarded by state_interfaces_.size() check).
     *   - Skip the SDK transfer state machine (sendNextCmd_ / TransferState polling).
     *   - Instead, write Cartesian waypoint values directly to command interfaces and
     *     use wall-clock time to determine when the trajectory is done.
     */
    controller_interface::return_type PTPTCPController::update(const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
    {
        // robot_state/state lives at state_interfaces_[7] on real HW — guard in sim.
        if (state_interfaces_.size() > 7)
        {
            RobotState robot_state = static_cast<RobotState>(state_interfaces_[7].get_value());

            if (robot_state == RobotState::eError)
            {
                if (!robot_in_error_.load(std::memory_order_acquire))
                {
                    robot_in_error_.store(true, std::memory_order_release);
                    RCLCPP_ERROR(get_node()->get_logger(), "Robot gone into error. Call ErrorRecoveryService to safely recover from the error and get into the home position.");
                }
            }
            else
            {
                if (robot_in_error_.load(std::memory_order_acquire))
                {
                    robot_in_error_.store(false, std::memory_order_release);
                    RCLCPP_INFO(get_node()->get_logger(), "Robot recovered from error. you can now start commanding the robot.");
                }
            }
        }

        bool has_new_goal = false;
        bool ongoing_prev_traj = false;

        {
            std::lock_guard<std::mutex> guard(traj_update_mutex_);
            has_new_goal = has_new_goal_;
            ongoing_prev_traj = ongoing_prev_traj_;
        }

        if (has_new_goal)
        {
            sendNextCmd_();
        }
        else if (ongoing_prev_traj)
        {
            updateFeedback_();
        }

        return controller_interface::return_type::OK;
    }

    rclcpp_action::GoalResponse PTPTCPController::handleGoal_(
        const rclcpp_action::GoalUUID &,
        std::shared_ptr<const FollowCartesianTrajectory::Goal> goal)
    {
        if (robot_in_error_.load(std::memory_order_acquire))
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Robot gone into error. Recover from error before attempting to give new target.");
            return rclcpp_action::GoalResponse::REJECT;
        }

        if (!goal)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Goal handle is null!");
            return rclcpp_action::GoalResponse::REJECT;
        }

        bool ongoing_prev_traj = false;
        bool has_new_goal = false;

        {
            std::lock_guard<std::mutex> guard(traj_update_mutex_);
            ongoing_prev_traj = ongoing_prev_traj_;
            has_new_goal = has_new_goal_;
        }

        if (ongoing_prev_traj || has_new_goal)
        {
            RCLCPP_WARN(get_node()->get_logger(), "Previous trajectory is still being processed, rejecting new goal.");
            return rclcpp_action::GoalResponse::REJECT;
        }

        // In sim, skip SDK-based validation (no hardware state to validate against).
        if (state_interfaces_.size() > 7)
        {
            if (data_validator_->validateRequest(*goal) != addverb_cobot::error_codes::NoError)
            {
                return rclcpp_action::GoalResponse::REJECT;
            }
        }
        else
        {
            // Basic sim validation: require at least 3 points (matching real HW requirement).
            if (goal->trajectory.points.size() < 3)
            {
                RCLCPP_WARN(get_node()->get_logger(), "ptp_tcp requires a minimum of 3 points.");
                return rclcpp_action::GoalResponse::REJECT;
            }
        }

        {
            std::lock_guard<std::mutex> g(traj_update_mutex_);
            has_new_goal_ = true;
        }

        current_goal_ = *goal;

        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
    }

    rclcpp_action::CancelResponse PTPTCPController::handleCancel_(
        const std::shared_ptr<GoalHandleFollowCartesianTrajectory>)
    {
        return rclcpp_action::CancelResponse::REJECT;
    }

    void PTPTCPController::handleAccepted_(
        const std::shared_ptr<GoalHandleFollowCartesianTrajectory> goal_handle)
    {
        std::lock_guard<std::mutex> guard(goal_handle_mutex_);
        if (!goal_handle)
        {
            RCLCPP_ERROR(get_node()->get_logger(), "Goal handle is null! Cannot accept goal.");
            throw std::runtime_error("Goal handle is null!");
        }
        goal_handle_ = goal_handle;
    }

    /**
     * @brief Send the next command in the queue to the hardware interface.
     *
     * SIM NOTE: On real HW this talks to the SDK transfer state machine via
     * state_interfaces_[6] (TransferState) and command_interfaces_[6/7] (time / TransferCommand).
     * In sim those interfaces don't exist (state_interfaces_.size() <= 7).
     * We skip the state machine and write the Cartesian waypoint values directly,
     * then start the wall-clock timer for updateFeedback_ to declare success.
     */
    void PTPTCPController::sendNextCmd_()
    {
        // SIM PATH: no SDK transfer state machine available.
        if (state_interfaces_.size() <= 7)
        {
            if (cur_index_ < static_cast<int>(current_goal_.trajectory.points.size()))
            {
                const auto &cartesian_point = current_goal_.trajectory.points[cur_index_].point;

                // command_interfaces_ layout must match the YAML:
                //   [0]=linear_x_velocity, [1]=linear_y_velocity, [2]=linear_z_velocity,
                //   [3]=angular_x_velocity, [4]=angular_y_velocity, [5]=angular_z_velocity
                // (same as real HW, just no [6]/[7] time/TransferCommand in sim).
                if (command_interfaces_.size() >= 6)
                {
                    command_interfaces_[0].set_value(cartesian_point.position.x);
                    command_interfaces_[1].set_value(cartesian_point.position.y);
                    command_interfaces_[2].set_value(cartesian_point.position.z);
                    command_interfaces_[3].set_value(cartesian_point.orientation.x);
                    command_interfaces_[4].set_value(cartesian_point.orientation.y);
                    command_interfaces_[5].set_value(cartesian_point.orientation.z);
                }
                cur_index_++;
            }
            else
            {
                // All waypoints dispatched — record target time and start execution timer.
                target_time_ = current_goal_.trajectory.points[cur_index_ - 1].time_from_start;
                cur_index_ = 0;

                {
                    std::lock_guard<std::mutex> guard(traj_update_mutex_);
                    has_new_goal_ = false;
                    ongoing_prev_traj_ = true;
                }
                start_time_ = std::chrono::high_resolution_clock::now();
            }
            return;
        }

        // REAL HW PATH: use SDK transfer state machine (unchanged from vendor).
        addverb_cobot::TransferState transfer_state = static_cast<addverb_cobot::TransferState>(state_interfaces_[6].get_value());

        if (transfer_state == addverb_cobot::TransferState::eNone || transfer_state == addverb_cobot::TransferState::eIdling)
        {
            double cmd = 1.0 * static_cast<int>(addverb_cobot::TransferCommand::eRcdNewTraj);
            command_interfaces_[7].set_value(cmd);
        }
        else if (transfer_state == addverb_cobot::TransferState::eWaitingForPoint)
        {
            if (robot_in_error_.load(std::memory_order_acquire))
            {
                {
                    std::lock_guard<std::mutex> guard(goal_handle_mutex_);
                    if (goal_handle_)
                    {
                        auto result = std::make_shared<FollowCartesianTrajectory::Result>();
                        RCLCPP_INFO(get_node()->get_logger(), "Goal rejected as robot in error.");
                        result->success = false;
                        result->message = "Goal rejected as robot in error";
                        goal_handle_->abort(result);
                        goal_handle_.reset();
                    }
                }
                {
                    std::lock_guard<std::mutex> guard(traj_update_mutex_);
                    has_new_goal_ = false;
                }
                double cmd = 1.0 * static_cast<int>(addverb_cobot::TransferCommand::eIdle);
                command_interfaces_[7].set_value(cmd);
                cur_index_ = 0;
            }
            else
            {
                if (cur_index_ < static_cast<int>(current_goal_.trajectory.points.size()))
                {
                    const auto &cartesian_point = current_goal_.trajectory.points[cur_index_].point;

                    command_interfaces_[0].set_value(cartesian_point.position.x);
                    command_interfaces_[1].set_value(cartesian_point.position.y);
                    command_interfaces_[2].set_value(cartesian_point.position.z);
                    command_interfaces_[3].set_value(cartesian_point.orientation.x);
                    command_interfaces_[4].set_value(cartesian_point.orientation.y);
                    command_interfaces_[5].set_value(cartesian_point.orientation.z);

                    const auto &time = current_goal_.trajectory.points[cur_index_].time_from_start;
                    command_interfaces_[6].set_value(time);

                    double cmd = 1.0 * static_cast<int>(addverb_cobot::TransferCommand::eTransferring);
                    command_interfaces_[7].set_value(cmd);

                    cur_index_++;
                }
                else
                {
                    double cmd = 1.0 * static_cast<int>(addverb_cobot::TransferCommand::ePublish);
                    command_interfaces_[7].set_value(cmd);
                    target_time_ = current_goal_.trajectory.points[cur_index_ - 1].time_from_start;
                    cur_index_ = 0;
                }
            }
        }
        else if (transfer_state == addverb_cobot::TransferState::eRejected)
        {
            {
                std::lock_guard<std::mutex> guard(goal_handle_mutex_);
                if (goal_handle_)
                {
                    auto result = std::make_shared<FollowCartesianTrajectory::Result>();
                    RCLCPP_INFO(get_node()->get_logger(), "Trajectory rejected because of infeasibility.");
                    result->success = false;
                    result->message = "Trajectory rejected.";
                    goal_handle_->abort(result);
                    goal_handle_.reset();
                }
            }
            {
                std::lock_guard<std::mutex> guard(traj_update_mutex_);
                has_new_goal_ = false;
            }
            double cmd = 1.0 * static_cast<int>(addverb_cobot::TransferCommand::eIdle);
            command_interfaces_[7].set_value(cmd);
        }
        else if (transfer_state == addverb_cobot::TransferState::ePublished)
        {
            double cmd = 1.0 * static_cast<int>(addverb_cobot::TransferCommand::eExecute);
            command_interfaces_[7].set_value(cmd);
            {
                std::lock_guard<std::mutex> guard(traj_update_mutex_);
                has_new_goal_ = false;
                ongoing_prev_traj_ = true;
            }
            start_time_ = std::chrono::high_resolution_clock::now();
        }
    }

    /**
     * @brief Update the feedback message based on the current state.
     *
     * SIM NOTE: On real HW, TransferState::eExecuting is polled from state_interfaces_[6].
     * In sim that interface doesn't exist — we use wall-clock time directly.
     */
    void PTPTCPController::updateFeedback_()
    {
        // SIM PATH: no TransferState — use wall-clock timer directly.
        if (state_interfaces_.size() <= 7)
        {
            double dt = std::chrono::duration_cast<std::chrono::duration<double>>(
                std::chrono::high_resolution_clock::now() - start_time_).count();

            if (dt >= (target_time_ + time_tolerance_))
            {
                bool should_allow_reset = false;

                {
                    std::lock_guard<std::mutex> guard(goal_handle_mutex_);
                    if (goal_handle_)
                    {
                        should_allow_reset = true;
                        auto result = std::make_shared<FollowCartesianTrajectory::Result>();
                        RCLCPP_INFO(get_node()->get_logger(), "Trajectory execution successful.");
                        result->success = true;
                        result->message = "Trajectory executed successfully within tolerance.";
                        goal_handle_->succeed(result);
                        goal_handle_.reset();
                    }
                }

                if (should_allow_reset)
                {
                    {
                        std::lock_guard<std::mutex> guard(traj_update_mutex_);
                        ongoing_prev_traj_ = false;
                    }
                    start_time_ = std::chrono::high_resolution_clock::now();
                }
                else
                {
                    RCLCPP_WARN(get_node()->get_logger(), "Waiting to acquire Goal handle, cannot reset ongoing previous trajectory");
                }
            }
            return;
        }

        // REAL HW PATH: poll TransferState (unchanged from vendor).
        addverb_cobot::TransferState transfer_state = static_cast<addverb_cobot::TransferState>(state_interfaces_[6].get_value());

        if (transfer_state == addverb_cobot::TransferState::eExecuting)
        {
            double dt = std::chrono::duration_cast<std::chrono::seconds>(std::chrono::high_resolution_clock::now() - start_time_).count();

            if (dt >= (target_time_ + time_tolerance_))
            {
                bool should_allow_reset = false;

                {
                    std::lock_guard<std::mutex> guard(goal_handle_mutex_);
                    if (goal_handle_)
                    {
                        should_allow_reset = true;
                        auto result = std::make_shared<FollowCartesianTrajectory::Result>();
                        RCLCPP_INFO(get_node()->get_logger(), "Trajectory execution successful.");
                        result->success = true;
                        result->message = "Trajectory executed successfully within tolerance.";
                        goal_handle_->succeed(result);
                        goal_handle_.reset();
                    }
                }

                if (should_allow_reset)
                {
                    {
                        std::lock_guard<std::mutex> guard(traj_update_mutex_);
                        ongoing_prev_traj_ = false;
                    }
                    start_time_ = std::chrono::high_resolution_clock::now();
                    double cmd = 1.0 * static_cast<int>(addverb_cobot::TransferCommand::eIdle);
                    command_interfaces_[7].set_value(cmd);
                }
                else
                {
                    RCLCPP_WARN(get_node()->get_logger(), "Waiting to acquire Goal handle, cannot reset ongoing previous trajectory");
                }
            }
            else
            {
                if (robot_in_error_.load(std::memory_order_acquire))
                {
                    {
                        std::lock_guard<std::mutex> guard(goal_handle_mutex_);
                        if (goal_handle_)
                        {
                            auto result = std::make_shared<FollowCartesianTrajectory::Result>();
                            RCLCPP_INFO(get_node()->get_logger(), "Goal rejected as robot went in error state.");
                            result->success = false;
                            result->message = "Goal rejected as robot went in error state";
                            goal_handle_->abort(result);
                            goal_handle_.reset();
                        }
                    }
                    {
                        std::lock_guard<std::mutex> guard(traj_update_mutex_);
                        ongoing_prev_traj_ = false;
                    }
                    double cmd = 1.0 * static_cast<int>(addverb_cobot::TransferCommand::eIdle);
                    command_interfaces_[7].set_value(cmd);
                }
            }
        }
    }

}
#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(
    addverb_cobot_controllers::PTPTCPController, controller_interface::ControllerInterface)