# Sagan: swerve robot ROS 2 workspace

ROS 2 workspace of Sagan, a four-wheel-steering (swerve) robot.
ROS 2 Humble, Ubuntu 22.04.

```
 teleop / Nav2 ──/cmd_vel──▶ swerve_controller ──▶ SwerveSystem (ros2_control plugin)
              ◀──/odom, tf──                              │ /swerve/low_cmd   ▲ /swerve/low_state
                                                          ▼                   │
                                    sim:=true   swerve_mujoco (MuJoCo + actuator models)
                                    sim:=false  swerve_driver (Yahboom + Feetech, to do)
```

Everything above the LowCmd / LowState topics is the same in simulation and
on the real robot.

| Package | What it holds |
| --- | --- |
| `swerve_msgs` | `LowCmd` / `LowState`: the boundary to the hardware (or the simulator) |
| `swerve_description` | `urdf/swerve.urdf` (ros2_control, TF, RViz) and the MuJoCo models `models/scene.xml` + `models/swerve_robot.xml`. Same geometry: keep them in step. |
| `swerve_mujoco` | Simulator: MuJoCo in real time, viewer, actuator models of the STS3215 servos and the Yahboom board + 520 motors, simulated Unitree L1 lidar + IMU |
| `swerve_hardware` | `SwerveSystem` ros2_control plugin: commands to LowCmd, LowState to joint states |
| `swerve_controller` | Swerve controller plugin: /cmd_vel to steering and wheel commands, wheel odometry |
| `swerve_bringup` | `robot.launch.py`, controller parameters, RViz config |
| `swerve_navigation` | `navigation.launch.py`: lidar to scan, SLAM (slam_toolbox), Nav2 (SmacPlanner2D + MPPI), RViz config |

## Build

Needs `pip install mujoco` (the C library comes with the Python package) and
`sudo apt install libglfw3-dev`. To use a MuJoCo release folder instead, add
`--cmake-args -DMUJOCO_DIR=<folder>`.

```
git clone git@github.com:AureoGD/Sagan.git ros2_ws
cd ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --verbose   # unit tests: kinematics, actuator models
```

## Run

```
ros2 launch swerve_bringup robot.launch.py                 # simulation with viewer
ros2 launch swerve_bringup robot.launch.py rviz:=true      # + RViz (odometry, TF)
ros2 launch swerve_bringup robot.launch.py world:=obstacles rviz:=true   # lidar test world
ros2 launch swerve_bringup robot.launch.py ground:=dirt headless:=true
ros2 launch swerve_bringup robot.launch.py sim:=false      # real robot (needs swerve_driver)
```

Drive it from another terminal:

```
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

`i`/`,` forward/back, `j`/`l` turn. Hold Shift for sideways motion (`J`/`L`):
the robot is holonomic. `/cmd_vel` must keep coming: the robot stops 0.5 s
after the last message.

Simulator viewer: Space pause, Backspace reset, T camera follows the robot,
L lidar points on/off (off by default: drawing them is slow on a VM), Esc quit. Mouse: left drag rotate, right drag pan, scroll zoom.

## Topics

| Topic | Type | |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/Twist` | in: body velocity (x forward, y left, yaw rate) |
| `/odom`, `/tf` | `nav_msgs/Odometry` | out: wheel odometry, odom -> base_link |
| `/joint_states` | `sensor_msgs/JointState` | out: steering and wheel joints |
| `/swerve/low_cmd` | `swerve_msgs/LowCmd` | plugin -> hardware: steering goals, wheel setpoints, enable |
| `/swerve/low_state` | `swerve_msgs/LowState` | hardware -> plugin: what the hardware reports (100 Hz) |
| `/swerve/ground_truth` | `nav_msgs/Odometry` | sim only: true pose, to check the odometry |
| `/unilidar/cloud` | `sensor_msgs/PointCloud2` | Unitree L1 cloud, frame `unilidar_lidar`, 10 Hz: x, y, z, intensity, ring, time |
| `/unilidar/imu` | `sensor_msgs/Imu` | L1 IMU, frame `unilidar_imu`, 250 Hz (no orientation) |
| `/clock` | `rosgraph_msgs/Clock` | sim only: simulation time |
| `/scan` | `sensor_msgs/LaserScan` | navigation: flat scan from the cloud, frame `base_link` |
| `/map`, `map -> odom` | `nav_msgs/OccupancyGrid`, tf | navigation: slam_toolbox map and drift correction |
| `/odometry/filtered` | `nav_msgs/Odometry` | navigation: EKF odometry (wheels + gyro) |
| `/imu/gyro_corrected` | `sensor_msgs/Imu` | navigation: L1 IMU with the gyro bias removed |
| `/goal_pose` | `geometry_msgs/PoseStamped` | navigation: goal (RViz 2D Goal Pose) |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | navigation: goal as an action, with feedback |

LowCmd / LowState arrays are ordered fl, fr, rl, rr; units rad, rad/s.

## Swerve controller

Parameters in `swerve_bringup/config/controllers.yaml`. Each update (100 Hz):

0. Deadband: a command whose fastest wheel would move slower than
   `cmd_deadband` (0.03 m/s) counts as zero. Planners dithering near zero
   would otherwise swing the steering back and forth, scrubbing the tyres
   and turning the chassis where odometry cannot see it.
1. Ramp the body velocity toward /cmd_vel (`max_linear_accel`,
   `max_angular_accel`). All components move together, so the wheels aim
   at the final direction from the start.
2. Inverse kinematics. Each wheel takes the angle inside the steering range
   (+/-90 deg) closest to where it is, reversing its speed if needed. At the
   limit it waits `flip_hysteresis` before flipping to the other side.
3. Stop, steer, go: if a wheel would swing more than `flip_stop_angle`
   while moving, the robot first brakes to a stop, then steers.
4. Pre-steer: wheel speeds are reduced while any steering error is above
   `steer_tolerance`, and stopped above `steer_stop`.
5. Odometry: least-squares body velocity from the measured steering angles
   and wheel speeds, integrated to /odom.

Steering range: with the STS3215 able to turn 360 deg, a wider range
(`max_steer_angle` and the joint limits) would remove most flips.

## Lidar (Unitree L1)

Mounted on a front bracket, dome axis tilted 90 deg: pointing straight
forward, so the L1 covers the whole half-space ahead. The
pose is in two places that must agree: body `lidar` in
`models/swerve_robot.xml` and `lidar_joint` in `urdf/swerve.urdf`.

The simulator casts rays with the L1 pattern from Unitree's specs (360 x 90
deg, 21600 points/s, 11 Hz rotation, 180 Hz vertical sweep, 0.05 to 30 m)
and publishes the same topics, frames and point fields as the real driver
(names in `sim.yaml`, marked CHECK DRIVER: confirm them in the driver's
documentation). The pattern is an approximation of the real one. Rays can
hit the robot's own body, as on the real robot, except the lidar housing.

With the 90 deg tilt about 62 % of the rays return (30 deg tilt: 16 %), the
ground is seen from right in front of the bumper (0.27 m from the robot
center) and about 470 points per cloud fall in the 0.10-1.0 m band used for
the SLAM scan (30 deg: about 40). Nothing behind the robot is seen. Rays hit
the robot's own front wheels, as on the real robot: the scan drops points
closer than 0.5 m to the center and the costmaps clear the footprint.

## Navigation (Nav2)

```
ros2 launch swerve_navigation navigation.launch.py                  # obstacle world, viewer, RViz
ros2 launch swerve_navigation navigation.launch.py world:=empty
ros2 launch swerve_navigation navigation.launch.py headless:=true   # no MuJoCo window
ros2 launch swerve_navigation navigation.launch.py sim:=false       # real robot
```

In RViz click **2D Goal Pose** (toolbar) and drag the goal on the map. The
Navigation 2 panel shows the state and can cancel. From a terminal:

```
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 3.2, y: 1.6}, orientation: {w: 1.0}}}}"
```

Pipeline:

```
/odom (wheels: vx, vy) ──────────────────────────┐
/unilidar/imu ─▶ gyro_bias_filter ─▶ /imu/gyro_corrected ─▶ EKF ─▶ odom -> base_link, /odometry/filtered
/unilidar/cloud ─▶ pointcloud_to_laserscan ─▶ /scan ─▶ slam_toolbox ─▶ /map, map -> odom
       │                                        │
       └───────────▶ costmaps (3D voxel layer) ◀┘
                          │
 goal ─▶ bt_navigator ─▶ planner (SmacPlanner2D) ─▶ controller (MPPI, Omni) ─▶ velocity_smoother ─▶ /cmd_vel
```

| File (`swerve_navigation/config/`) | |
| --- | --- |
| `pointcloud_to_laserscan.yaml` | flat 360 deg scan from the cloud, points 0.10 to 1.0 m above the ground |
| `slam_toolbox.yaml` | online async mapping; `mode: localization` to reuse a saved map |
| `nav2_params.yaml` | footprint, costmaps, planner, MPPI, speed limits |
| `ekf.yaml` | robot_localization: wheel vx, vy + gyro yaw rate |

Choices, and why:

- **Heading from the gyro, not the wheels.** Wheel odometry misses yaw
  when the tyres scrub (steering in place, tight turns) or the robot
  touches something; in tests it drifted up to 40 deg and SLAM, with the
  sparse scan of the L1 at the 30 deg tilt used then, could not recover. The EKF takes the yaw
  rate from the L1 IMU and only vx, vy from the wheels. With the EKF running,
  the controller does not publish odom -> base_link
  (`robot.launch.py odom_tf:=false`); `/odom` is still the raw wheel
  odometry.
- **Gyro bias.** `gyro_bias_filter.py` estimates the gyro offset whenever the
  wheels say the robot is still (first estimate 2.5 s after start: keep the
  robot still at startup) and publishes the corrected IMU. The simulator
  adds a bias (`lidar.gyro_bias` in `sim.yaml`) so this is exercised.
- **Footprint** 0.70 x 0.70 m + 5 cm padding. Inflation 0.8 m.
- **Costmaps use the 3D cloud** (voxel layer, obstacles from 5 cm up): the
  flat scan starts at 10 cm, and the wheels (r = 0.10 m) cannot climb an
  8 cm step. The scan is only for SLAM.
- **Global costmap is a 40 x 40 m rolling window**, not the SLAM map: the
  L1 sees few obstacles in open ground, so the SLAM map can be small, and a
  goal outside it could not be planned. Any goal within 20 m can be, through
  unknown space if needed.
- **MPPI with the Omni model**, but mostly forward: the L1 looks forward and
  cannot see low obstacles beside or behind the robot. Limits: forward
  1.0 m/s (the Yahboom board's 1000 mm/s wheel limit), reverse 0.2 m/s,
  sideways 0.35 m/s, 1.5 rad/s, 1.0 m/s^2 (velocity smoother). Raise `vy_max` / `vx_min` if the robot gets more
  sensors.

Save the map: `ros2 run nav2_map_server map_saver_cli -f ~/maps/lab`.

## Actuator parameters (simulator)

All in `swerve_mujoco/config/sim.yaml`. Most are placeholders until we
measure the real hardware. To fit them, record on the bench:

1. **Wheels:** a speed setpoint step (e.g. 0 to 10 rad/s), wheels in the air
   and on the ground, logging the board's speed reading. Gives
   `wheel.time_constant`, `wheel.dead_time`, and the acceleration on the
   ground (`wheel.stall_torque`).
2. **Steering:** goal steps of 10, 45 and 90 degrees, logging position and
   load. Gives `steer.kp`, `steer.kd`, `steer.no_load_speed`.
3. **Buses:** the rate you really get writing and reading all 4 servos and
   the board (`cmd_rate`, `state_rate`, latencies).

Then replay the same commands in the simulator and adjust until the curves
match.
