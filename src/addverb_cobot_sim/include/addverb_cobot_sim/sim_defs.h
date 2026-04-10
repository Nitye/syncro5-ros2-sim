/**
 * @file sim_defs.h
 * @brief Standalone definitions for simulation package.
 *        Replaces the proprietary utility package deps so this package
 *        builds without the vendor SDK.
 */

#ifndef SIM_DEFS_H_
#define SIM_DEFS_H_

namespace addverb_cobot_sim
{
    /// @brief DOF of the robot
    constexpr int n_dof = 6;

    /// @brief Joint velocity limits (rad/s) - from robot_config_info.h
    constexpr double vel_maxabs =  0.5;
    constexpr double vel_minabs = -0.5;

    /// @brief Effort limits (Nm) - from robot_config_info.h
    constexpr double effort_maxabs =  60.0;
    constexpr double effort_minabs = -60.0;

    /**
     * @brief Mirrors the RobotState enum from utility/hardware_interface_defs.h.
     *        The real hardware plugin writes robot_status_ as:
     *            robot_status_ = 1.0 * static_cast<int>(robot_state_)
     *        So the integer values here must match the real enum exactly.
     *        In simulation there is no robot_state interface at all,
     *        so this enum is only used if we ever add a mock state interface.
     */
    enum class RobotState : int
    {
        eBase   = 0,
        eMotion = 1,
        eError  = 2
    };

} // namespace addverb_cobot_sim

#endif // SIM_DEFS_H_
