# Addverb Syncro 5: ROS 2 Gazebo Digital Twin

> **JRD301 – Mini Project in Robotics, IIT Delhi (Feb – May 2026)**
> Carried out under the guidance of **Prof. Shubhendu Bhasin**.
> The physical Addverb Syncro 5 arm used for validation is in the **Control Lab of the Department of Electrical Engineering, IIT Delhi**.

**About this project:** this is a **student project** built on top of Addverb's open-source [`cobot_ros2`](https://github.com/HumanoidAddverb/cobot_ros2) code for the Syncro 5 arm. It isn't an official Addverb product. It's meant to help people who are new to robotics get a feel for writing control algorithms: they can test controllers safely in simulation first, and deploy them on the real hardware only after they work in simulation.

| Real arm (Control Lab, EE Dept., IIT Delhi) | Simulation (Ignition Gazebo) |
|:---:|:---:|
| <img src="docs/media/syncro5_real_arm.jpg" height="360" alt="Addverb Syncro 5 arm in the lab"> | <img src="docs/media/syncro5_gazebo.jpg" height="360" alt="Syncro 5 in Ignition Gazebo"> |

A ROS 2 Humble + Ignition Gazebo digital twin of the **Addverb Syncro 5**, a 6-DOF collaborative robot arm with a Robotiq 2F-85 gripper. It swaps the arm's real hardware interface for `gz_ros2_control`'s `GazeboSimSystem`, so the vendor's `ros2_control` controller plugins can be developed and tested safely in simulation and then run on the physical arm. Simulated runs were recorded and compared against the same commands on the real arm.

Built on top of Addverb's publicly available [`cobot_ros2`](https://github.com/HumanoidAddverb/cobot_ros2) packages.

## Highlights

- **8 controllers across 4 control paradigms:** direct command (position / velocity / effort), joint and Cartesian jogging, and point-to-point trajectories in joint space and Cartesian space.
- **Simulation patches for the vendor controllers:** hardware-only checks (the arm's `robot_state/state` GPIO interface and the SDK's trajectory transfer state machine) are bypassed when those interfaces don't exist in Gazebo, while the real-hardware code paths are kept intact.
- **One URDF / `ros2_control` configuration per control mode:** command interfaces are isolated per mode so that Gazebo doesn't write "phantom" zero commands to unclaimed interfaces, which otherwise corrupts the physics when several command types are declared at once.
- **Sim-to-real comparison:** `/joint_states` was recorded with rosbag for each test and compared against the same command on the physical arm.
- **A launch file per mode** (position, velocity, effort, PTP, jogging, combined), plus RViz visualisation and KDL-based dynamics utilities.

## Sim vs. real results

**Point-to-point joint trajectory** (3 waypoints, `FollowJointTrajectory`): all 6 joints reach the same final targets in simulation (reds) and on the real arm (blues). The simulation settles faster (11 s vs. 47 s), so time is normalised to compare the shape.

<img src="docs/media/ptp_joint_sim_vs_real.png" alt="PTP joint controller: simulation vs real arm">

**Cartesian jogging** (`linear.x = -1, linear.y = 5`): the real arm's IK backend distributes the motion across all 6 joints, while in simulation the Twist is written directly to joint velocities. This is the expected limitation described below.

<img src="docs/media/cartesian_jog_sim_vs_real.png" alt="Cartesian jogging: simulation vs real arm">

## Control stack

```
┌──────────────────────── Controller Manager (100 Hz) ────────────────────────┐
│ Velocity │ Effort │ Joint Jog │ Cartesian Jog │ PTP Joint │ PTP TCP │ Fwd Pos │
├─────────────────────────────────────────────────────────────────────────────┤
│              gz_ros2_control / GazeboSimSystem (replaces real HW)            │
├─────────────────────────────────────────────────────────────────────────────┤
│                           Ignition Gazebo physics                            │
└─────────────────────────────────────────────────────────────────────────────┘
```

## Packages

| Package | Role |
|---|---|
| `addverb_cobot_msgs` | Custom messages, services and actions (jogging, Cartesian trajectories, gripper) |
| `utility` | Shared C++ utilities: data validation/conversion and KDL dynamics |
| `addverb_cobot_controllers` | The controller plugins, patched for simulation |
| `addverb_cobot_description` | URDF/xacro, STL meshes, `ros2_control` config and RViz config |
| `addverb_cobot_bringup` | Launch files for each simulation mode |

## Quick start

Requires ROS 2 Humble, Ignition Gazebo (Fortress), `gz_ros2_control`, and **Addverb's cobot backend** installed at `/opt/addverb/cobot_backend` (it comes with Addverb's [`cobot_ros2`](https://github.com/HumanoidAddverb/cobot_ros2) repository). See the [setup guide](setup_usage.md) for details.

```bash
git clone https://github.com/Nitye/syncro5-ros2-sim.git ~/addverb_ws
cd ~/addverb_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build
source install/setup.bash   # also sets the Gazebo and backend library paths

ros2 launch addverb_cobot_bringup sim_pos.launch.py
ros2 topic pub --once /forward_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.0, -0.5, 0.3, 0.0, 0.0, 0.0, 0.0]}"
```

## Documentation

- **[Architecture & package reference](architecture.md):** control stack, sim-vs-hardware design, URDF layout, how each controller works, joint limits and known limitations.
- **[Setup & controller usage guide](setup_usage.md):** build steps, launch files, step-by-step usage for every controller, monitoring, troubleshooting and a command cheat sheet.

## Known limitations

- In simulation, the Cartesian jogging and Cartesian PTP controllers write their values directly to joint interfaces. True Cartesian motion needs the real arm's IK backend.
- In velocity, jogging and effort modes there is no built-in gravity compensation: the arm falls if commands stop.
- Gripper, impedance, gravity-compensation and free-drive controllers are not yet adapted for simulation.

See [architecture.md](architecture.md#6-known-limitations) for the full list.

## Future work

- Adapt the remaining controllers (gripper, impedance, gravity compensation) and model contacts in simulation.
- Quantify joint-position error between simulation and the real arm across all controller types.
- Close the loop between software and hardware so the simulation acts as a true digital twin.

## Repository layout

```
src/          ROS 2 packages (colcon workspace)
test_bags/    rosbag2 recordings of /joint_states from simulated controller test runs
docs/media/   images used in this README
architecture.md, setup_usage.md
```

## Status

- `master`: working simulation with all controllers listed above.
- `custom-hw-interface`: an early, non-working attempt at a custom hardware interface (work in progress).

## Acknowledgements

- **Prof. Shubhendu Bhasin** (IIT Delhi), for guidance throughout the JRD301 project.
- The **Control Lab, Department of Electrical Engineering, IIT Delhi**, for access to the Syncro 5 arm.
- The original controller, message, utility and description packages are from Addverb's [`cobot_ros2`](https://github.com/HumanoidAddverb/cobot_ros2) repository. The original package maintainers are listed in each `package.xml`. This project is not affiliated with or endorsed by Addverb.
