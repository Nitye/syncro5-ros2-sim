# Addverb Syncro 5 — Gazebo Simulation
## Setup & Controller Usage Guide
*ROS 2 Humble | Ignition Gazebo | gz_ros2_control*

---

## 1. Prerequisites

| Dependency | Notes |
|---|---|
| ROS 2 Humble | |
| Ignition Gazebo (Fortress+) | Compatible with `ros_gz_sim` |
| `gz_ros2_control` | `ros-humble-gz-ros2-control` |
| `ros2_control` / `controller_manager` | `ros-humble-ros2-control` |
| `ros2_controllers` | `ros-humble-ros2-controllers` (includes `forward_command_controller`, `joint_state_broadcaster`) |
| `rclcpp_action` | `ros-humble-rclcpp-action` |
| `control_msgs` | `ros-humble-control-msgs` (for `FollowJointTrajectory` action) |
| `kdl_parser` | `ros-humble-kdl-parser` (needed by `utility` package) |
| `xacro` | `ros-humble-xacro` |
| **Addverb cobot backend** | Prebuilt headers and shared libraries from Addverb's [`cobot_ros2`](https://github.com/HumanoidAddverb/cobot_ros2) repository, installed at `/opt/addverb/cobot_backend` (see below) |

All ROS dependencies can be installed with `rosdep` (see Build).

### Installing the Addverb cobot backend

The controller and utility packages compile against Addverb's prebuilt backend. Follow the installation steps in Addverb's `cobot_ros2` README, which copy its `cobot_backend` folder into `/opt/addverb/`:

```bash
sudo mkdir -p /opt/addverb/
sudo cp -r cobot_backend /opt/addverb/
```

If the backend is installed somewhere else, pass its location at build time:

```bash
colcon build --cmake-args -DCOBOT_UI_BACKEND_DIR=/path/to/cobot_backend
```

If the backend is missing, the build stops with a clear error message.

---

## 2. Build

```bash
# The repository root is a colcon workspace (packages live in src/)
git clone https://github.com/Nitye/syncro5-ros2-sim.git ~/addverb_ws

source /opt/ros/humble/setup.bash
cd ~/addverb_ws
rosdep install --from-paths src --ignore-src -y
colcon build

source install/setup.bash
```

> `addverb_cobot_msgs` and `utility` must finish before `addverb_cobot_controllers`. `colcon` resolves build order automatically from `package.xml` dependencies.

**Sourcing sets everything up.** Sourcing `install/setup.bash` also sets the environment variables needed at runtime, so no manual exports in `~/.bashrc` are required:

| Variable | Set by | Purpose |
|---|---|---|
| `IGN_GAZEBO_RESOURCE_PATH` / `GZ_SIM_RESOURCE_PATH` | `addverb_cobot_description` | Lets Gazebo resolve the arm's `package://` mesh paths |
| `IGN_GAZEBO_SYSTEM_PLUGIN_PATH` / `GZ_SIM_SYSTEM_PLUGIN_PATH` | `addverb_cobot_description` | Lets Gazebo find the `gz_ros2_control-system` plugin |
| `LD_LIBRARY_PATH` (`/opt/addverb/cobot_backend/lib`) | `utility` | Lets the controller plugins load Addverb's backend libraries |

Source it in every new terminal, or add `source ~/addverb_ws/install/setup.bash` to your `~/.bashrc`.

---

## 3. Launch Files — Quick Reference

| Launch file | URDF / interfaces | Controllers spawned (and initial state) | Use for |
|---|---|---|---|
| `sim_pos.launch.py` | `heal_pos` / position | `joint_state_broadcaster` ✅, `forward_position_controller` ✅ | Direct position commands |
| `sim_vel.launch.py` | `heal_vel` / velocity | `joint_state_broadcaster` ✅, `velocity_controller` ⏸ | Joint velocity control |
| `sim_effort.launch.py` | `heal_effort` / effort | `joint_state_broadcaster` ✅, `effort_controller` ✅ | Torque / gravity comp |
| `sim_ptp.launch.py` | `heal_pos` / position | `joint_state_broadcaster` ✅, `ptp_joint_controller` ✅, `ptp_tcp_controller` ⏸ | Point-to-point trajectories |
| `sim_cartesian_jogging.launch.py` | `heal_vel` / velocity | `joint_state_broadcaster` ✅, `cartesian_jogging_controller` ⏸, `joint_jogging_controller` ⏸ | Interactive jogging |
| `sim.launch.py` | `heal` / all | `joint_state_broadcaster` ✅, `effort_controller` ✅, `forward_position_controller` ⏸, `velocity_controller` ⏸ | Multi-mode testing |

✅ = spawned active automatically &nbsp;&nbsp; ⏸ = spawned inactive, activate manually

> ⚠ Never run two launch files simultaneously. Each spawns its own `controller_manager`. Running both creates duplicate nodes and undefined behavior.

---

## 4. Position Mode

```bash
ros2 launch addverb_cobot_bringup sim_pos.launch.py
```

`forward_position_controller` activates automatically after ~5 s. No further steps needed.

**Send a command** — 7 values: joints 1–6 (rad) + `finger_joint` (m, range 0.0–0.725):

```bash
ros2 topic pub --once /forward_position_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, -0.5, 0.3, 0.0, 0.0, 0.0, 0.0]}"
```

> ⚠ Default Gazebo PID gains may cause overshoot and oscillation. Tune `kp`/`ki`/`kd` in `heal.xacro` under the `gazebo_ros2_control` plugin block if needed.

---

## 5. Velocity Mode

```bash
ros2 launch addverb_cobot_bringup sim_vel.launch.py
```

`velocity_controller` spawns **inactive**. Follow these steps in order:

**Step 1 — Start a publisher first (mandatory):**

```bash
# In a new terminal
ros2 topic pub /velocity_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 50
```

**Step 2 — Activate the controller:**

```bash
ros2 control set_controller_state velocity_controller active
```

**Step 3 — Send velocity commands** (rad/s, 6 joints):

```bash
ros2 topic pub /velocity_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.3, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 50
```

**Deactivate:**

```bash
ros2 control set_controller_state velocity_controller inactive
```

> ⚠ Zero velocity = no torque in Gazebo → arm falls under gravity. Never let the publisher die while the controller is active.

---

## 6. Effort Mode

```bash
ros2 launch addverb_cobot_bringup sim_effort.launch.py
```

`effort_controller` activates automatically. Publish torques (Nm) for joints 1–6:

```bash
ros2 topic pub /effort_controller/commands \
  std_msgs/msg/Float64MultiArray \
  "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 100
```

Joint effort limits: joints 1–3 → ±150 Nm, joints 4–6 → ±80 Nm.

> `EffortController` holds the **last commanded torque** until a new message arrives — always publish explicit zeros before stopping. For gravity compensation, publish torques computed by `KdlUtil.computeGravityComp()` from the `utility` package, reading current positions from `/joint_states`.

---

## 7. PTP Joint Mode

```bash
ros2 launch addverb_cobot_bringup sim_ptp.launch.py
```

`ptp_joint_controller` activates automatically. `ptp_tcp_controller` spawns inactive.

**Send a joint trajectory goal** via the action interface:

```bash
ros2 action send_goal /ptp_joint_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "{
    trajectory: {
      joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6'],
      points: [
        { positions: [0.1, -0.2, 0.3, -0.4, 0.5, -0.6],
          time_from_start: {sec: 5, nanosec: 0} },
        { positions: [0.2, -0.1, 0.4, -0.3, 0.6, -0.5],
          time_from_start: {sec: 10, nanosec: 0} },
        { positions: [0.0,  0.0, 0.0,  0.0, 0.0,  0.0],
          time_from_start: {sec: 15, nanosec: 0} }
      ]
    },
    goal_time_tolerance: {sec: 2, nanosec: 0}
  }"
```

**Goal rules:**
- Single-point goal: any `time_from_start` value is valid.
- Multi-point goal: **minimum 3 points** required; `time_from_start` must be monotonically increasing.
- `goal_time_tolerance` must be > 1.2 s (default used otherwise).
- A new goal is rejected while a previous one is in progress. Cancel is not supported — wait for completion.

**How sim execution works:** waypoints are written sequentially to position command interfaces. The controller waits `target_time + time_tolerance` wall-clock seconds, then checks joint positions against a 0.03 rad tolerance and reports success.

---

## 8. PTP TCP Mode

Activate from within `sim_ptp.launch.py` (both PTP controllers share the same launch):

```bash
ros2 control set_controller_state ptp_tcp_controller active
# Optionally deactivate ptp_joint_controller first if you don't want both active:
ros2 control set_controller_state ptp_joint_controller inactive
```

**Send a Cartesian trajectory goal:**

```bash
ros2 action send_goal /ptp_tcp_controller/follow_cartesian_trajectory \
  addverb_cobot_msgs/action/FollowCartesianTrajectory '{
    trajectory: {
      points: [
        { point: {position: {x: 0.3, y: 0.0, z: 0.5},
                  orientation: {x: 0.0, y: 0.0, z: 0.0}},
          time_from_start: 3.0 },
        { point: {position: {x: 0.4, y: 0.1, z: 0.4},
                  orientation: {x: 0.0, y: 0.0, z: 0.0}},
          time_from_start: 6.0 },
        { point: {position: {x: 0.3, y: 0.0, z: 0.5},
                  orientation: {x: 0.0, y: 0.0, z: 0.0}},
          time_from_start: 9.0 }
      ]
    }
  }'
```

> ⚠ **Sim limitation:** Cartesian values are written numerically as joint angles (position interface). Motion is **not real Cartesian** — it is only geometrically correct when used with the hardware backend's IK solver. Minimum 3 points required.

---

## 9. Jogging Mode

```bash
ros2 launch addverb_cobot_bringup sim_cartesian_jogging.launch.py
```

Both jogging controllers spawn **inactive**. They share the same `joint/velocity` interfaces — only one can be active at a time.

### 9.1 Cartesian Jogging

**Step 1 — Start a publisher first:**

```bash
ros2 topic pub /cartesian_jogging_controller/cartesian_jogging/command \
  geometry_msgs/msg/Twist \
  "{linear: {x: 0.0, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" --rate 50
```

**Step 2 — Activate:**

```bash
ros2 control switch_controllers --activate cartesian_jogging_controller
```

**Step 3 — Jog** (values are written as joint velocities in sim):

```bash
ros2 topic pub /cartesian_jogging_controller/cartesian_jogging/command \
  geometry_msgs/msg/Twist \
  "{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" --rate 50
```

### 9.2 Joint Jogging

**Step 1 — Start a publisher first:**

```bash
ros2 topic pub /joint_jogging_controller/joint_jogging/command \
  addverb_cobot_msgs/msg/JointJoggingVelocity \
  "{jvel_scaling_factor: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 50
```

**Step 2 — Activate:**

```bash
ros2 control switch_controllers --activate joint_jogging_controller
```

**Step 3 — Jog** (per-joint velocity scaling factors):

```bash
ros2 topic pub /joint_jogging_controller/joint_jogging/command \
  addverb_cobot_msgs/msg/JointJoggingVelocity \
  "{jvel_scaling_factor: [0.2, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 50
```

### 9.3 Switching Between Jogging Controllers

```bash
ros2 control switch_controllers \
  --deactivate cartesian_jogging_controller \
  --activate joint_jogging_controller
```

> ⚠ Both jogging controllers zero all joints when zero-velocity commands are sent or when the publisher disappears. The arm falls under gravity — always maintain an active publisher.

---

## 10. Combined Mode

```bash
ros2 launch addverb_cobot_bringup sim.launch.py
```

Loads all interfaces (`position + velocity + effort`). `effort_controller` activates automatically; others spawn inactive. Activate one at a time:

```bash
ros2 control set_controller_state forward_position_controller active
```

> ⚠ Never activate `forward_position_controller` and `velocity_controller` simultaneously — they conflict over position interfaces.

---

## 11. Monitoring

```bash
ros2 control list_controllers              # list all controllers and states
ros2 control list_hardware_interfaces      # list claimed / unclaimed interfaces
ros2 topic echo /joint_states              # stream joint positions, velocities, efforts
ros2 action list                           # list available action servers
```

---

## 12. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| Build fails: `Addverb cobot backend not found` | Backend not installed at `/opt/addverb/cobot_backend` | Install it (Section 1) or pass `-DCOBOT_UI_BACKEND_DIR=<path>` |
| Arm is invisible in Gazebo, or no `controller_manager` appears, or controllers fail with `libdata_handler.so: cannot open shared object file` | Workspace not sourced in this terminal | `source install/setup.bash` (it sets the Gazebo and backend library paths) |
| Controller fails to activate: `missing state interface robot_state/state` | `states:` key present in YAML | Remove the `states:` key entirely from `ros2_control.yaml` for that controller |
| Arm falls immediately after velocity / jogging controller activates | No publisher connected at activation time | Start the publisher **before** activating (Sections 5, 9) |
| Arm falls under gravity in effort mode | Zero effort commands | Publish KDL-computed gravity torques continuously |
| PTP goal rejected: `Previous trajectory is still being processed` | Previous goal not finished | Wait for completion; cancel is not supported |
| PTP TCP goal rejected immediately | Fewer than 3 points in trajectory | Send at least 3 Cartesian points |
| Cartesian jogging has unexpected joint motion | In sim, Twist values are mapped to joint velocities, not Cartesian | Expected behaviour; true Cartesian requires hardware IK |
| Two jogging controllers conflict | Both `cartesian_jogging_controller` and `joint_jogging_controller` active | Use `switch_controllers` to deactivate one before activating the other |
| Joint overshoots / oscillates in position mode | Default Gazebo PID gains | Tune `kp`/`ki`/`kd` in `heal.xacro` under `gazebo_ros2_control` plugin |
| `colcon build` fails on `addverb_cobot_controllers` | `utility` or `addverb_cobot_msgs` not built first | Include all packages in the same `colcon build` call |

---

## 13. Quick Command Cheatsheet

```bash
# ── BUILD ────────────────────────────────────────────────────────────────────
colcon build --packages-select \
  addverb_cobot_msgs utility \
  addverb_cobot_controllers addverb_cobot_description addverb_cobot_bringup
source install/setup.bash

# ── LAUNCH ───────────────────────────────────────────────────────────────────
ros2 launch addverb_cobot_bringup sim_pos.launch.py
ros2 launch addverb_cobot_bringup sim_vel.launch.py
ros2 launch addverb_cobot_bringup sim_effort.launch.py
ros2 launch addverb_cobot_bringup sim_ptp.launch.py
ros2 launch addverb_cobot_bringup sim_cartesian_jogging.launch.py
ros2 launch addverb_cobot_bringup sim.launch.py

# ── ACTIVATE / SWITCH ────────────────────────────────────────────────────────
ros2 control set_controller_state velocity_controller active
ros2 control set_controller_state ptp_tcp_controller active
ros2 control switch_controllers --deactivate cartesian_jogging_controller \
                                --activate joint_jogging_controller

# ── POSITION (7 joints: joint1..6 rad + finger_joint m) ──────────────────────
ros2 topic pub --once /forward_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, -0.5, 0.3, 0.0, 0.0, 0.0, 0.0]}"

# ── VELOCITY (6 joints, rad/s) ────────────────────────────────────────────────
ros2 topic pub /velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.3, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 50

# ── EFFORT (6 joints, Nm) ─────────────────────────────────────────────────────
ros2 topic pub /effort_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 100

# ── JOINT JOGGING (6 scaling factors) ────────────────────────────────────────
ros2 topic pub /joint_jogging_controller/joint_jogging/command \
  addverb_cobot_msgs/msg/JointJoggingVelocity \
  "{jvel_scaling_factor: [0.2, 0.0, 0.0, 0.0, 0.0, 0.0]}" --rate 50

# ── CARTESIAN JOGGING (Twist) ─────────────────────────────────────────────────
ros2 topic pub /cartesian_jogging_controller/cartesian_jogging/command \
  geometry_msgs/msg/Twist \
  "{linear: {x: 0.1, y: 0.0, z: 0.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}" --rate 50

# ── PTP JOINT (action, min 3 points for multi-waypoint) ──────────────────────
ros2 action send_goal /ptp_joint_controller/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory "{
    trajectory: {
      joint_names: ['joint1','joint2','joint3','joint4','joint5','joint6'],
      points: [
        {positions: [0.1,-0.2,0.3,-0.4,0.5,-0.6], time_from_start: {sec: 5}},
        {positions: [0.2,-0.1,0.4,-0.3,0.6,-0.5], time_from_start: {sec: 10}},
        {positions: [0.0, 0.0,0.0, 0.0,0.0, 0.0], time_from_start: {sec: 15}}
      ]
    },
    goal_time_tolerance: {sec: 2}
  }"

# ── PTP TCP (action, min 3 points required) ───────────────────────────────────
ros2 action send_goal /ptp_tcp_controller/follow_cartesian_trajectory \
  addverb_cobot_msgs/action/FollowCartesianTrajectory '{
    trajectory: {points: [
      {point: {position: {x: 0.3, y: 0.0, z: 0.5}, orientation: {x: 0.0, y: 0.0, z: 0.0}}, time_from_start: 3.0},
      {point: {position: {x: 0.4, y: 0.1, z: 0.4}, orientation: {x: 0.0, y: 0.0, z: 0.0}}, time_from_start: 6.0},
      {point: {position: {x: 0.3, y: 0.0, z: 0.5}, orientation: {x: 0.0, y: 0.0, z: 0.0}}, time_from_start: 9.0}
    ]}
  }'

# ── MONITOR ───────────────────────────────────────────────────────────────────
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /joint_states
ros2 action list
```
