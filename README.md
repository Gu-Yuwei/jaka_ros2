# JAKA ROS 2 TCP/IP driver

The `arm-foxy` branch builds `jaka_driver` on ARM64/Foxy and x86-64/Humble without the JAKA SDK. Build only the driver and its message dependency. The separate MoveIt server still uses its own SDK.

## Quick start on Xavier

From the repository root in Bash, with ROS 2 Foxy installed, run

```bash
source /opt/ros/foxy/setup.bash
sudo apt install nlohmann-json3-dev ros-foxy-control-msgs
colcon build --packages-up-to jaka_driver --symlink-install
source install/setup.bash
ros2 launch jaka_driver robot_start.launch.py ip:=192.168.3.50 light_topic:=true
```

Replace `192.168.3.50` with the controller IPv4 address. For Zsh, use `setup.zsh`. For Humble, substitute `humble` for `foxy` in the setup and package names.

Use **one** [TCP 10001](https://www.jaka.com/docs/documents/TCPIP172/en/tcpip.html) client. Stop any previous driver first. A connection failure or invalid reply ends the command session. Verify the robot has stopped before calling `/jaka_driver/login`. The driver never resends an interrupted move.

Use a client with the same `control_msgs` action definition as the server. Foxy and Humble have different `FollowJointTrajectory` fields. For a first test, send the goal from the Xavier Foxy shell.

## Joint trajectory action

Send the **entire trajectory in one goal**. The driver samples it every 8 ms and calls `servo_j(ABS)`.

The action checks three fresh frames on TCP **10000** before enabling servo. The 8 ms loop sends one absolute `servo_j` request to TCP **10001** and checks its reply each cycle. The standalone `/jaka_driver/servo_j` service takes incremental radians. A separate receiver checks controller flags and tracking error. A disconnect, missing field or 40 ms gap aborts the goal. Reconnecting never resumes a goal.

| Goal field | What to send |
| --- | --- |
| `trajectory.joint_names` | All six names, `joint_1` through `joint_6`, each once. Use this order for every array. |
| `trajectory.points` | 2–7501 waypoints. Leave `accelerations` and `effort` empty. |
| `points[].positions` | Six **absolute angles in radians**. Include unchanged joints at every point. |
| `points[].velocities` | Optional. Six values in rad/s at every point select cubic Hermite interpolation. Omit this field everywhere for linear interpolation. |
| `points[].time_from_start` | Cumulative time in `{sec, nanosec}`. Start at zero and increase strictly. Total duration must be 8 ms to 60 s. |
| `trajectory.header.stamp` | Optional. Omit to start after checks, or supply an absolute system time in `{sec, nanosec}` up to 10 s ahead. |

**1. Check the start pose.** The robot must be enabled and stationary. The first point must match each measured joint within 0.002 rad by default. The driver does not move to the starting pose.

```bash
ros2 topic echo /jaka_driver/joint_position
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

Both position topics share the host receive timestamp and continue during trajectories. They pause when power is off or no fresh frames arrive. Action feedback uses the same measured joints.

Full mode targets 10 Hz. Light mode publishes only joint and TCP positions with a default period of 20 ms (target 50 Hz). Override `tcp_period_ms` to change the light-mode topic period independently of the controller push rate.

```bash
ros2 launch jaka_driver robot_start.launch.py ip:=<your-robot-ip> light_topic:=true
```

Keep the [port 10000 fields](https://www.jaka.com/docs/documents/TCPIP172/en/tcpip.html) above plus `inpos`, `powered_on`, `enabled`, `emergency_stop`, `protective_stop`, `on_soft_limit`, `drag_status`, `paused`, `interp_state` and `errcode` enabled. Verify complete frames arrive less than 40 ms apart before running a trajectory.

## Driver services

The following motion examples can move a powered, enabled robot. Check the target and workspace first.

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
