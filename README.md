# Improved Features

## Joint trajectory action

Send the **entire trajectory in one goal**. The driver uses [SDK EDG](https://www.jaka.com/docs/documents/SDK172/zh/_downloads/JAKA-SDK-Developer-Manual-V1.7.2-ZH.pdf#page=136) mode 0. Keep UDP **10020** free on the driver host and reachable from the controller. The driver selects the local IPv4 address from the TCP 10000 connection.

The driver enters ServoMove, checks three fresh EDG frames and sends absolute joint positions every 8 ms with `edg_servo_j`, starting at sample zero. It holds the endpoint until three consecutive frames confirm settling. An EDG sequence gap, 16 ms without fresh feedback or a missed dispatch aborts the goal. The driver exits ServoMove and closes EDG on completion or interruption.

| Goal field | What to send |
| --- | --- |
| `trajectory.joint_names` | All six names, `joint_1` through `joint_6`, each once. Use this order for every array. |
| `trajectory.points` | 2–7501 waypoints. Leave `accelerations` and `effort` empty. |
| `points[].positions` | Six **absolute angles in radians**. Include unchanged joints at every point. |
| `points[].velocities` | Optional. Six values in rad/s at every point select cubic Hermite interpolation. Omit this field everywhere for linear interpolation. |
| `points[].time_from_start` | Cumulative time in `{sec, nanosec}`. Start at zero and increase strictly. Total duration must be 8 ms to 60 s. |
| `trajectory.header.stamp` | Optional. Omit to start after checks, or supply an absolute system time in `{sec, nanosec}` up to 10 s ahead. Allow at least 0.5 s for EDG setup. Late starts abort. |

**1. Check the start pose.** The robot must be enabled and stationary. The first point must match each measured joint within 0.002 rad by default. The driver does not move to the starting pose.

```bash
ros2 topic echo /jaka_driver/joint_position --once
```

**2. Send the goal.** This example moves J1 from 0 to 0.010 rad in 1 s, passing 0.005 rad at 0.5 s. J2–J6 stay fixed.

> **This command can move the robot.** Replace all three points with your verified trajectory. The driver uses [A5 joint limits](src/jaka_description/urdf/jaka_a5.urdf) and defaults to 0.8 rad/s and 1.6 $rad/s^2$ per joint.

```bash
ros2 action send_goal /jaka_driver/follow_joint_trajectory \
  control_msgs/action/FollowJointTrajectory --feedback '
trajectory:
  joint_names: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6]
  points:
    - positions:  [0.000, 1.0, -1.0, 0.5, 1.0, 0.0]
      velocities: [0.000, 0.0,  0.0, 0.0, 0.0, 0.0]
      time_from_start: {sec: 0, nanosec: 0}
    - positions:  [0.005, 1.0, -1.0, 0.5, 1.0, 0.0]
      velocities: [0.015, 0.0,  0.0, 0.0, 0.0, 0.0]
      time_from_start: {sec: 0, nanosec: 500000000}
    - positions:  [0.010, 1.0, -1.0, 0.5, 1.0, 0.0]
      velocities: [0.000, 0.0,  0.0, 0.0, 0.0, 0.0]
      time_from_start: {sec: 1, nanosec: 0}
'
```

**3. Check the result.** `--feedback` shows `desired`, `actual` and `error`. Look for `SUCCEEDED` and `error_code: 0`. For rejected goals, check the driver log. For aborted goals, read `error_string`.

## Measured feedback

The driver logs in automatically and opens one read-only connection to TCP **10000**. Set `auto_login:=false` for manual login. Login leaves robot power, enable state and controller push settings unchanged.

| Topic under `/jaka_driver/` | Source and units |
| --- | --- |
| `joint_position` | `joint_actual_position` converted to radians in `joint_1` to `joint_6` order |
| `tool_position` | `actual_position` in mm and RPY degrees, with `jaka_user_frame_<current_user_id>` |
| `robot_states` | Controller flags from the same stream, full mode only |

Both position topics use TCP 10000 and share the host receive timestamp throughout motion. They pause when power is off or frames are stale. Action feedback reports sampled EDG joint positions and velocities against the last dispatched target. The 125 Hz servo loop runs independently of ROS publication.

Full mode targets 10 Hz. Light mode publishes only joint and TCP positions with a default period of 20 ms (target 50 Hz). Override `tcp_period_ms` to change the light-mode topic period independently of the controller push rate.

```bash
ros2 launch jaka_driver robot_start.launch.py ip:=<your-robot-ip> light_topic:=true
```

Keep the [port 10000 fields](https://www.jaka.com/docs/documents/TCPIP172/en/tcpip.html) above plus `inpos`, `powered_on`, `enabled`, `emergency_stop`, `protective_stop`, `on_soft_limit`, `drag_status`, `paused`, `interp_state` and `errcode` enabled. Controller faults and disconnects abort the action. The TCP status timeout is 150 ms.

---
---

# jaka_ros2 Package

The Humble `jaka_driver` package bundles **JAKA SDK 2.3.4** for Linux x86_64 and AArch64. CMake selects the target library. The separate `jaka_planner` package still uses its own SDK.

## Quick Start
Before installing and building the **jaka_ros2** package, ensure that your system is running **Ubuntu 22.04 (Jammy)** and **ROS 2 Humble** as the middleware framework for compatibility and stability.

## Build Instructions

### 1. Clone the repository

#### a. Clone with HTTPS:
```bash
git clone https://github.com/JAKARobotics/jaka_ros2.git
```

#### b. Clone with SSH:
```bash
git clone git@github.com:JAKARobotics/jaka_ros2.git
```

### 2. Build the packages
```bash
cd <path-to-where-the-repository-is-cloned>/jaka_ros2
sudo apt install nlohmann-json3-dev
colcon build --symlink-install
```

For the driver alone, including native AArch64 builds, use `colcon build --packages-up-to jaka_driver`. The AArch64 library requires GLIBC 2.29 and GLIBCXX 3.4.26 or later.

### 3. Setup the terminal environment
```bash
echo "source <path-to-where-the-repository-is-cloned>/jaka_ros2/install/setup.bash" >> ~/.bashrc
source ~/.bashrc
```


## Start the JAKA Driver Server and Call Functional Services
### 1. Start the `jaka_driver` server passing the `<robot_ip>` parameter via the ros2 launch command
```bash
ros2 launch jaka_driver robot_start.launch.py ip:=<robot_ip>
```

### 2. Call various functional services with parameters through ros2 service call
    
#### a. Joint motion:
```bash
ros2 service call /jaka_driver/joint_move jaka_msgs/srv/Move "{pose: [0.0, 1.57, -1.57, 1.57, 1.57, 0.0], has_ref: false, ref_joint: [0], mvvelo: 0.5, mvacc: 0.5, mvtime: 0.0, mvradii: 0.0, coord_mode: 0, index: 0}"
```

#### b. Linear motion:
```bash
ros2 service call /jaka_driver/linear_move jaka_msgs/srv/Move "{pose: [111.126, 282.111, 271.55, 3.142, 0.0, -0.698], has_ref: false, ref_joint: [0], mvvelo: 100, mvacc: 100, mvtime: 0.0, mvradii: 0.0, coord_mode: 0, index: 0}"
```

#### c. Forward kinematic solution:
```bash
ros2 service call /jaka_driver/get_fk jaka_msgs/srv/GetFK "{joint: [0, 1.57, -1.57, 1.57, 1.57, 0]}"
```

#### d. Inverse kinematics solution:
```bash
ros2 service call /jaka_driver/get_ik jaka_msgs/srv/GetIK "{ref_joint: [0, 1.57, -1.57, 1.57, 1.57, 0], cartesian_pose: [130.7, 116, 291, 3.13, 0.0, -1.5707]}"
```

## MoveIt 2 and RViz: Plan and Execute Trajectories with a Real JAKA Robot
This section describes how to start the **MoveIt 2** server and **RViz** for planning and executing trajectories with a real JAKA robot. Ensure that **MoveIt 2** (version **2.2+** recommended) is installed before proceeding.

### Precondition
Ensure `jaka_driver` is not running, as **MoveIt 2** and the **JAKA ROS driver** cannot operate simultaneously.

### Start the MoveIt 2 Server
Launch the **MoveIt 2** server by replacing `<robot_ip>` and `<robot_model>` with the actual robot IP and model (e.g., `zu3`, `s5`, `a12`, `minicobo`, etc.):
```bash
ros2 launch jaka_planner moveit_server.launch.py ip:=<robot_ip> model:=<robot_model>
```

### Start MoveIt 2 Client in RViz
In a new terminal, launch the MoveIt 2 RViz interface:
```bash
ros2 launch jaka_<robot_model>_moveit_config demo.launch.py
```
**Note:** The parameter `use_sim` (used to enable/disable RViz simulation mode) is `false` by default, no need to specify unless you want clarity.

### Plan & Execute Trajectories in RViz
Use RViz to plan and execute motions for the JAKA robot with **interactive markers**.

## jaka_ros2 Official Documentation

For **detailed instructions and advanced usage** of jaka_ros2 package, refer to the [JAKA ROS 2 Documentation](jaka_ros2_documentation.md).

For **Chinese version** of the documentation, refer to  [JAKA ROS 2 Documentation-中文版](jaka_ros2_documentation-中文版.md).

## Release Notes
Want to know what's new in the latest version? Check out the [Release Notes](release_notes.md) for highlights, new features, and important improvements introduced in this release.
