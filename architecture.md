# Addverb Syncro 5 — Gazebo Simulation
## Architecture & Package Reference
*ROS 2 Humble | Ignition Gazebo | gz_ros2_control*

---

## 1. Overview

This package provides an Ignition Gazebo simulation for the Addverb Syncro 5 6-DOF robotic arm. It is derived from the vendor `cobot_ros2` codebase with one structural change: `GazeboSimSystem` replaces the real hardware interface layer so the same controller plugins run in both sim and on the physical arm.

Eight controllers are available across four control paradigms: direct command (position/velocity/effort), jogging (joint and Cartesian), and point-to-point trajectory (joint-space and Cartesian-space). All controllers are sim-patched — hardware-specific guards (`robot_state/state`, SDK transfer state machine) are conditionally bypassed when the corresponding state interfaces are absent in Gazebo.

---

## 2. Package Structure

| Package | Role |
|---|---|
| `addverb_cobot_msgs` | Custom messages/services/actions: `JointJoggingVelocity`, `CartesianPoint`, `CartesianTrajectory`, `FollowCartesianTrajectory`, `Gripper`, etc. |
| `utility` | Shared C++ utilities: `DataValidator`, `DataCommunicator`, `DataConverter`, `KdlUtil` (gravity/coriolis via KDL), hardware interface type defs |
| `addverb_cobot_controllers` | Six vendor controller plugins, all sim-patched (see Section 4) |
| `addverb_cobot_description` | URDF xacros, STL meshes, `ros2_control.yaml`, RViz config |
| `addverb_cobot_bringup` | Launch files for each simulation mode |

---

## 3. Architecture

### 3.1 Control Stack

```
┌─────────────────────────────────────────────────────────────────────┐
│                      Controller Manager (100 Hz)                     │
├──────────┬──────────┬──────────┬──────────┬───────────┬────────────┤
│ Velocity │  Effort  │  Joint   │Cartesian │ PTP Joint │  PTP TCP   │
│  Ctrl    │  Ctrl    │  Jogging │  Jogging │   Ctrl    │   Ctrl     │
├──────────┴──────────┴──────────┴──────────┴───────────┴────────────┤
│        forward_position_controller  (generic ros2_controllers)       │
├─────────────────────────────────────────────────────────────────────┤
│              gz_ros2_control / GazeboSimSystem                       │
│            (Hardware Interface — replaces real HW in sim)            │
├─────────────────────────────────────────────────────────────────────┤
│                       Ignition Gazebo Physics                         │
└─────────────────────────────────────────────────────────────────────┘
```

### 3.2 Sim vs Real Hardware — The robot_state/state Problem

On the real arm, a GPIO interface `robot_state/state` (GPIO 11) is published by the hardware driver and encodes the arm FSM state:

| Value | `RobotState` enum | Meaning |
|---|---|---|
| `0.0` | `eBase` | Idle — commands accepted |
| `1.0` | `eMotion` | In motion — commands accepted |
| `2.0` | `eError` | Fault — all commands zeroed |

`GazeboSimSystem` does not create GPIO interfaces, so `robot_state/state` never appears in simulation. All vendor controllers are patched to make this optional: the `states` YAML key is simply omitted for controllers that don't need it in sim, keeping `state_interfaces_` empty and bypassing the `eError` gate entirely.

`ptp_joint_controller` and `ptp_tcp_controller` additionally depend on a `TransferState` SDK interface (real HW: `state_interfaces_[6]` = TransferState, `state_interfaces_[7]` = robot_state). In sim, the transfer state machine is bypassed entirely — waypoints are written directly to position command interfaces and a wall-clock timer determines completion.

> **Rule:** Never add a `states:` key to a controller's YAML section unless you need real-hardware validation. Omit the key completely for sim — an empty list still triggers the hardware guard.

### 3.3 URDF / Xacro Layout

| Mode | Entry xacro | ros2_control xacro | Exposed command interfaces |
|---|---|---|---|
| Position / PTP | `heal_pos.urdf.xacro` | `heal_ros2_control_pos.xacro` | `position` (joints 1–6 + finger) |
| Velocity / Jogging | `heal_vel.urdf.xacro` | `heal_ros2_control_vel.xacro` | `velocity` (joints 1–6) + `position` (finger) |
| Effort | `heal_effort.urdf.xacro` | `heal_ros2_control_effort.xacro` | `effort` + `position` (joints 1–6 + finger) |
| Combined | `heal.urdf.xacro` | `heal_ros2_control.xacro` | `position` + `velocity` + `effort` (all joints) |

Interfaces are isolated per mode to prevent `GazeboSimSystem` from writing phantom zeros on unclaimed interfaces, which corrupts physics when multiple command types are declared but only one controller is active.

### 3.4 Controller Summary

| Controller | Plugin | Interface type | Topic / Action | Default spawn state |
|---|---|---|---|---|
| `joint_state_broadcaster` | `joint_state_broadcaster/JointStateBroadcaster` | State (read only) | `/joint_states` | **Active** |
| `forward_position_controller` | `forward_command_controller/ForwardCommandController` | `position` (7 joints) | `/forward_position_controller/commands` | **Inactive** |
| `velocity_controller` | `addverb_cobot_controllers/VelocityController` | `velocity` (6 joints) | `/velocity_controller/commands` | **Inactive** |
| `effort_controller` | `addverb_cobot_controllers/EffortController` | `effort` (6 joints) | `/effort_controller/commands` | Varies by launch |
| `joint_jogging_controller` | `addverb_cobot_controllers/JointJoggingController` | `velocity` (6 joints) | `~/joint_jogging/command` | **Inactive** |
| `cartesian_jogging_controller` | `addverb_cobot_controllers/CartesianJoggingController` | `velocity` (6 joints) | `~/cartesian_jogging/command` | **Inactive** |
| `ptp_joint_controller` | `addverb_cobot_controllers/PTPJointController` | `position` (6 joints) | `~/follow_joint_trajectory` (action) | **Active** (sim_ptp) |
| `ptp_tcp_controller` | `addverb_cobot_controllers/PTPTCPController` | `position` (6 joints) | `~/follow_cartesian_trajectory` (action) | **Inactive** (sim_ptp) |

---

## 4. Controller Internals

### 4.1 VelocityController

Subscribes to `Float64MultiArray` on `~/commands`. Uses a `RealtimeBuffer` to decouple the ROS subscriber from the `update()` loop.

- **Sanity check:** requires exactly one publisher live on the topic. Zero or >1 publishers → `setZeroCmd_()` (all joints zeroed immediately).
- **Sim guard:** `state_interfaces_` empty → skips `robot_state/state` check and SDK validation; only checks message data size ≥ `n_dof` (6).
- ⚠ Zero velocity = no torque in Gazebo — arm falls under gravity. Always keep a publisher alive.

### 4.2 EffortController

Subscribes to `Float64MultiArray` on `<controller_name>/commands`. Commands are stored in `commanded_effort_` behind a mutex, written to hardware each `update()` tick.

- **No publisher count check** (unlike velocity/jogging controllers). Holds the last commanded torque until a new message arrives — always publish explicit zeros before stopping.
- **Sim guard:** `state_interfaces_` empty → skips `robot_state/state` check.
- ⚠ Zero torque = free fall. Gravity compensation must be applied externally via `KdlUtil.computeGravityComp()`.

### 4.3 JointJoggingController

Subscribes to `addverb_cobot_msgs/msg/JointJoggingVelocity` on `~/joint_jogging/command`. Same `RealtimeBuffer` + single-publisher sanity-check pattern as `VelocityController`.

- Command field: `jvel_scaling_factor[6]` — per-joint velocity scaling factors written directly to `joint/velocity` interfaces.
- **Sanity check:** requires exactly one publisher. Zero or ≥2 publishers → zeros all joints.
- **Sim guard:** `state_interfaces_` empty → skips SDK validation.
- ⚠ Same gravity caveat as VelocityController. Must start a publisher before activation.

### 4.4 CartesianJoggingController

Subscribes to `geometry_msgs/msg/Twist` on `~/cartesian_jogging/command`. Same `RealtimeBuffer` + sanity-check pattern.

- Twist fields: `linear.{x,y,z}` → command interfaces `[0,1,2]`, `angular.{x,y,z}` → `[3,4,5]`.
- In sim, these map to `joint/velocity` interfaces — **this is not true Cartesian control**. The Twist values are written numerically as joint velocities. True Cartesian execution requires the hardware backend's IK solver.
- **Cannot be active simultaneously with `joint_jogging_controller`** — both claim the same 6 velocity interfaces.
- **Sim guard:** `state_interfaces_` empty → skips SDK validation.

### 4.5 PTPJointController

Action server on `~/follow_joint_trajectory` (`control_msgs/action/FollowJointTrajectory`).

- **Sim path:** bypasses the SDK transfer state machine. Waypoints are written sequentially to position command interfaces each `update()` cycle (`cur_index_` tracks progress). A wall-clock timer starts after the last waypoint is dispatched and fires at `target_time + time_tolerance` to call `goal_handle_->succeed()`.
- **Real HW path:** uses the full SDK `TransferState` state machine via `state_interfaces_[6/7]` (unchanged vendor code).
- Goal rules: ≥1 waypoint; multi-point trajectories require ≥3 points; `time_from_start` must be monotonically increasing. Goals are rejected while a previous trajectory is in progress.
- Position tolerance for success: `0.03 rad` (default). Exceeded at completion → `PATH_TOLERANCE_VIOLATED` in result, but goal still succeeds.
- **Cancel always rejected** (`CancelResponse::REJECT`). Let the trajectory finish.

### 4.6 PTPTCPController

Action server on `~/follow_cartesian_trajectory` (`addverb_cobot_msgs/action/FollowCartesianTrajectory`).

- **Sim path:** same bypass pattern as `PTPJointController`. `CartesianTrajectoryPoint.point.position.{x,y,z}` and `.orientation.{x,y,z}` are written as joint angles to the 6 position command interfaces — **values are treated as joint angles by Gazebo, not Cartesian coordinates**. Real Cartesian motion requires the hardware backend IK.
- **Minimum 3 points required** in both sim and real HW.
- `time_tolerance_` defaults to 2.0 s for completion detection.
- **Cancel always rejected.**

---

## 5. Joint Limits

| Joint | Position (rad) | Velocity (rad/s) | Effort (Nm) |
|---|---|---|---|
| `joint1` | ±π (~±180°) | ±1.8 | ±150 |
| `joint2` | −2.05 / +0.75 | ±1.8 | ±150 |
| `joint3` | ±1.0 (~±57°) | ±1.8 | ±150 |
| `joint4` | ±π | ±1.8 | ±80 |
| `joint5` | ±π | ±1.8 | ±80 |
| `joint6` | ±π | ±1.8 | ±80 |
| `finger_joint` | 0.0 – 0.725 m | — | — |

---

## 6. Known Limitations

- **Gravity compensation (velocity / jogging modes):** zero-velocity command = no holding torque → free fall. Compensate externally using `KdlUtil.computeGravityComp()` from the `utility` package, reading `/joint_states` and publishing counteracting efforts on a separate effort channel.
- **Gravity compensation (effort mode):** must continuously publish non-zero torques matching current gravity load.
- **Cartesian control in sim is not real Cartesian:** `cartesian_jogging_controller` and `ptp_tcp_controller` write Twist/Cartesian values numerically as joint velocities/positions respectively. True Cartesian motion requires the hardware backend IK solver.
- **PTP TCP requires ≥3 points:** sending fewer is rejected.
- **Jogging controllers are mutually exclusive:** `cartesian_jogging_controller` and `joint_jogging_controller` both claim `joint/velocity` interfaces. Only one can be active at a time — use `switch_controllers` to swap.
- **Publisher-before-activate rule:** `VelocityController`, `JointJoggingController`, and `CartesianJoggingController` require a live publisher before activation. Activating with no publisher causes the sanity check to zero all joints on the first `update()` tick.
- **PTP cancel rejected:** both PTP controllers return `CancelResponse::REJECT`. Wait for the trajectory to finish or let it time out.
