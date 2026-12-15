# Sagan: swerve robot ROS 2 workspace

ROS 2 workspace of Sagan, a four-wheel-steering (swerve) robot: 0.49 x 0.42 m
with the wheels straight, 0.50 x 0.50 m envelope at any steering angle (the
rule 2.4 limit), steering axes on a 0.37 m square, wheels 120 mm (the real
robot's 130 mm wheels make it 0.51 m, 1 cm over),
Feetech STS3215 steering servos (direct drive, +/-180 deg), 520 motors on a
Yahboom Quad MD board, Unitree L1 lidar.
ROS 2 Humble, Ubuntu 22.04.

```
 teleop / Nav2 ──/cmd_vel──▶ swerve_controller ──▶ SwerveSystem (ros2_control plugin)
              ◀──/odom, tf──                              │ /swerve/low_cmd   ▲ /swerve/low_state
                                                          ▼                   │
                                    sim:=true   swerve_mujoco (MuJoCo + actuator models)
                                    sim:=false  swerve_driver (Yahboom + Feetech, design: docs/swerve_driver.md)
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

**On a new PC** (Ubuntu 22.04), `setup_pc.sh` checks everything the
simulation needs, installs what is missing in the right order (ROS 2 Humble,
the packages in the `package.xml` files, MuJoCo), builds and runs a short
simulator test without windows:

```
sudo apt install git
git clone https://github.com/AureoGD/Sagan.git ~/sagan/ros2_ws
cd ~/sagan/ros2_ws
./setup_pc.sh --check     # only report what is missing
./setup_pc.sh             # install, build, test
```

By hand: needs `pip install mujoco` (the C library comes with the Python package) and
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
ros2 launch swerve_bringup robot.launch.py world:=gaps      # three 0.60 m openings
ros2 launch swerve_bringup robot.launch.py world:=terrain   # grass, dirt and rock
ros2 launch swerve_bringup robot.launch.py world:=trek1     # Trekking courses trek1..trek5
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
   (+/-170 deg, `max_steer_angle`) with the smallest swing from where it
   is, reversing its speed if needed. The swing is counted through zero, as
   the servo really turns (the +/-180 deg seam is never crossed). Up to
   `flip_hysteresis` (10 deg) past the limit is used before flipping, which
   is exactly the servo's +/-180 deg.
3. Stop, steer, go: if a wheel would swing more than `flip_stop_angle`
   while moving, the robot first brakes to a stop, then steers.
4. Pre-steer: wheel speeds are reduced while any steering error is above
   `steer_tolerance`, and stopped above `steer_stop`.
5. Odometry: least-squares body velocity from the measured steering angles
   and wheel speeds, integrated to /odom.

Steering range: the STS3215 turns the module directly, single-turn position
mode, 4096 steps = 360 deg, so the joints are limited to +/-180 deg.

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
/unilidar/cloud ─▶ cloud_deskew ─▶ /unilidar/cloud_deskewed ─▶ pointcloud_to_laserscan ─▶ /scan ─▶ slam_toolbox ─▶ /map, map -> odom
                                         │                                                 │
                                         └──────────────▶ costmaps (3D voxel layer) ◀─────┘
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
- **Footprint** 0.50 long x 0.46 m wide, no padding. The chassis is 0.42 m
  wide and the wheels reach 0.21 m to the side when straight (0.23 m steered
  20 deg; along a narrow passage they stay near straight). At 0.49 m (35 deg)
  the controller fought the 0.60 m trek1 channel and touched its wall; the
  full envelope, any steering angle, is 0.50 x 0.50 m. Obstacles count from
  0.10 to 0.60 m high (the robot is at most 0.50 m tall, so the 0.65 m trek3
  tunnel roof is passable). Both costmaps use
  a 2.5 cm grid (on 5 cm the centre of such an opening rounds into the
  inscribed zone); inflation falls off fast (local 0.5 m, scaling 10; global
  0.7 m, scaling 5).
- **Heading kept on the path** (MPPI PathAngleCritic from 0.2 rad): a square
  robot fits a 0.60 m opening only within about 15 deg of square. With the
  default (1.0 rad) the heading drifted 25-30 deg and the robot wedged
  itself in doorways.
- **Cloud deskew** (`cloud_deskew.py`). The L1 takes 0.1 s per cloud; turning
  at 1.5 rad/s the robot rotates 8.6 deg meanwhile, smearing walls by up to
  11 cm (90th percentile). Every point carries its time, so the node moves
  it to where the lidar was at the cloud stamp, using `/odometry/filtered`.
  Measured on wall points: 11.1 -> 1.1 cm turning, 3.8 -> 1.1 cm driving.
  SLAM pose error on the gap course dropped from 0.6-0.7 m / 13-17 deg to
  1-20 cm / under 4 deg.
- **Cloud levelling** (also `cloud_deskew.py`; `level:=true` on the launch,
  off by default). On rough
  ground the chassis pitches up to 8 deg (trek2 grass) and the EKF is
  planar, so the floor 4 m ahead appeared 0.5 m "up": phantom walls in the
  scan, the costmaps and the SLAM map (the trek2 map came out smeared). The
  node estimates the tilt from the L1 IMU (gyro, pulled towards the
  accelerometer's gravity direction less the robot's own acceleration,
  `level_tau` 1 s) and rotates each cloud level. Phantom floor points 1-4 m
  ahead on trek2: 727 -> 189 over a 15 s drive. On a flat floor the
  estimate still errs by up to 2 deg while turning on the spot (the
  accelerometer shakes when the wheels scrub), which made Nav2 slower on
  trek1 (46 -> 61 s to a goal): use it outdoors only.
- **Costmaps use the 3D cloud** (voxel layer, obstacles from 10 cm up).
  At 5 cm the trek3 speed bumps (4.5 cm) plus lidar noise were lethal and
  the robot never crossed them. Trade-off: a 6-10 cm curb is not seen.
- **Global costmap is a 32 x 32 m rolling window** in mapping mode (the
  whole saved map in localization mode): the L1 sees few obstacles in open
  ground, so the SLAM map can be small, and a goal outside the window could
  not be planned (at 24 m, a marker 14 m away failed and the recovery drove
  the robot into the border). Farther goals: send waypoints
  (NavigateThroughPoses).
- **MPPI with the Omni model**, but mostly forward: the L1 looks forward and
  cannot see low obstacles beside or behind the robot. Limits: forward
  1.0 m/s (the Yahboom board's 1000 mm/s wheel limit), reverse 0.2 m/s,
  sideways 0.35 m/s, 1.5 rad/s, 1.0 m/s^2 (velocity smoother). Raise `vy_max` / `vx_min` if the robot gets more
  sensors.

Save the map: `ros2 run nav2_map_server map_saver_cli -f ~/maps/lab`.

## Trekking test courses

Five courses built from the Copa Pinhao Trekking rules (revision
08/05/2026), generated by `swerve_description/scripts/make_trekking.py`
(edit that script, not the XML; it also checks each course against the
rules). The robot starts on marker 1 at the origin, facing +x.

All five have **flat ground** for first tests (the default). The uneven
versions (trek2 grass, dirt with ruts and gravel; trek3 speed bumps and a
ramped deck) come back with `python3 scripts/make_trekking.py --rough`
(from `swerve_description`, then `colcon build`); with the 65 mm wheels the
robot stalls in the trek2 ruts and on the trek3 bumps.

| World | What it tests | Optional passages |
| --- | --- | --- |
| `trek1` | indoor basics: boxes, a column, wall hiding marker 4 from 3 | P1 gate 0.9 m (x0.85), P2 far gate (x0.6), P3 channel 0.60 x 2 m (x0.15) |
| `trek2` | outdoor field: puddles (friction 0.25), trees, boulders, hedge; parallelogram arena (`--rough`: grass, dirt with ruts, gravel, relief up to 11 cm) | P1 between rocks (x0.85), P2 east gate (x0.6), P3 0.60 m gap at the hedge (x0.15) |
| `trek3` | tunnel 0.80 m wide with roof at 0.65 m (`--rough`: two 4.5 cm speed bumps across the hall, 8 cm deck with 10 deg ramps) | P1 gate (x0.85), P2 gate (`--rough`: over the deck) (x0.6), P3 tunnel (x0.15) |
| `trek4` | moving obstacles (0.80 m tall, up to 1 m/s, random pattern, rule 3.13-3.15): one in a 2 m lane through a wall, one in the open; fixed 0.70 m door as the safe way round | P1 gate (x0.85), P2 the moving-obstacle lane (x0.5, rule 3.17) |
| `trek5` | 8 scattered boxes and columns, 50 cm cones on markers 2-4 (pushable, rule 3.5), wet floor (friction 0.3), painted lines; parallelogram arena | P1 gate (x0.8), P2 far gate (x0.6), P3 0.60 m chicane (x0.15) |

Markers are 1 x 1 m yellow plates (2 mm); passages are blue lines on the
floor. `models/trek/<world>.yaml` lists the markers, obstacles, passages and
moving obstacles. The moving obstacles are mocap bodies named `mover_*`; the
simulator moves them (new random pattern each run; `movers.seed` in
`sim.yaml` to repeat one) and publishes them on `/swerve/movers`.

Timed attempt, judged by the rules on the simulator's ground truth:

```
ros2 launch swerve_navigation navigation.launch.py world:=trek1
ros2 run swerve_navigation trekking_referee.py --course trek1            # markers only
ros2 run swerve_navigation trekking_referee.py --course trek1 --bonus    # through the passages
```

The referee sends the legs to Nav2 (NavigateThroughPoses), starts the next
leg as soon as the robot touches a plate, and ends the attempt like a judge
would: obstacle or border touched, robot stuck, tipped over, or 10 minutes
up. It prints the time at each marker, the passages crossed and the score
(time x multipliers); `--log run.json` saves the track. The robot is judged
as a 0.50 m square (`--robot-size`), the worst case over steering angles.

## Competition workflow: map first, then plan the route

The markers do not move once the competition starts (rule 4.1) and the field
is open for testing (rule 4.10), so the field can be mapped beforehand and
the attempts run on that map with a precomputed route.

**1. Map the field** (open test time). Put the robot on marker 1, start
mapping and drive it over the whole field (teleop or 2D Goal Pose):

```
ros2 launch swerve_navigation navigation.launch.py sim:=false            # mode:=mapping is the default
ros2 run teleop_twist_keyboard teleop_twist_keyboard
ros2 run swerve_navigation record_field.py ~/maps/arena_field.yaml       # markers and passages
ros2 run swerve_navigation save_map.py ~/maps/arena                      # when the map is complete
```

`record_field.py`: drive onto each marker centre and type `m <k>`; type
`c <k>` if it has a cone; for each optional passage type `p <name> <mult>`
and click both ends of its line in RViz with **Publish Point**; type `z`
and click two corners of the area where a moving obstacle runs (its traces
in the map would otherwise block that area, as they did the trek4 lane);
`w` writes the file. `save_map.py` writes `arena.yaml/.pgm` (occupancy grid) and
`arena.posegraph/.data` (slam_toolbox pose graph). The map is in the frame
of the start pose: always start mapping on marker 1.

**2. Plan the route** (offline, in the pit):

```
ros2 run swerve_navigation plan_route.py --map ~/maps/arena.yaml \
    --field ~/maps/arena_field.yaml --out ~/maps/arena_route.yaml
```

It finds the shortest safe paths between the markers and both sides of
every passage on the map, tries every way of taking the passages (which leg,
order, direction, or not at all) and keeps the best score: estimated time
(length / `--speed` + `--passage-time` per passage) x multipliers. It prints
the options it compared and draws the route (`arena_route.png`). Options:
`--no-passages`, `--require P1,P3`, `--exclude P2`, `--speed`.
First it cleans the map: the clear zones become free, and with
`--min-blob N` occupied specks under N cells too (off by default: thin
posts map as fragments of 1-4 cells and would be erased). The cleaned map is written as `arena_clean.yaml`; Nav2 plans
on it in localization mode.

**3. Attempt**: localize on the saved map and drive the route:

```
ros2 launch swerve_navigation navigation.launch.py sim:=false mode:=localization map:=~/maps/arena
ros2 run swerve_navigation trekking_mission.py --route ~/maps/arena_route.yaml [--wait-start]
```

In localization mode slam_toolbox matches the scans to the saved pose graph
and the global costmap starts from the saved map (static layer) plus the
live lidar, so new and moving obstacles are still avoided. The mission drives
each leg in stages. For each passage: Nav2 takes the robot to a point 0.5 m
before the entry, facing along the passage (if that point is unreachable,
to the entry itself); then the mission drives it straight along the line
through entry and exit on `/cmd_vel` (`--pass-speed` 0.35 m/s), heading
fixed, correcting the side offset from the map pose and moving forward only
once within a few cm and degrees of the line. With the wheels straight the
robot is 0.42 m wide: 9 cm a side in a 0.60 m gap. MPPI could not do that
last metre from a slight angle (trek2, trek5: "Optimizer fail to compute
path"). The straight drive stops for anything in the corridor ahead
(`/scan`) and hands over to Nav2 if blocked, off the line or not
progressing; its log gives the offset and heading error at start and end.
`plan_route.py` puts the entry and exit 0.7 m from the line, or further out
where the robot has room to turn (`--open-clearance` 0.45 m): beyond the
ends of a long channel or tunnel, not inside it. Each passage is checked to
really be crossed (otherwise tried again, up to `--passage-retries`, then
dropped); then the marker. It turns
the light on (`/trekking/light`, std_msgs/Bool) when its
estimated footprint overlaps the plate by 10 cm (an early light ends the
attempt, rule 4.6) and goes straight on to the next leg.
The simulated robot shows that light as a lamp on the rear of the deck:
dark green off, light green on (the simulator subscribes to
`/trekking/light`; the referee also switches it when it drives).

In simulation the same steps work on the Trekking worlds;
`record_field.py out.yaml --from-course trek1` copies the true field, and
`trekking_referee.py --course trek1 --judge-only` scores the attempt from
the ground truth while the mission drives.

Notes: the SLAM map is 2.5 cm (at 5 cm, walls came out up to a cell
thicker and a 0.60 m channel read 0.50 m: unplannable). Nav2 uses custom
behavior trees (`behavior_trees/`): a new plan every second, but when it
fails the robot keeps driving on the last good path if that still ends at
the goal and is not blocked (in the 0.60 m trek1 channel a replan from
slightly off-centre fails, "Starting point in lethal space", and stopping
there left the robot stuck; our BT nodes `CopyPath` and `PathUsable` are
in `src/swerve_bt_nodes.cpp`), recoveries
clear the costmaps and wait, no back-up and no spin (the lidar cannot see
behind or beside the robot; a back-up drove it into the border).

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

**Wheel torque limits what Sagan can climb.** With the Yahboom MD520Z30
spec (0.47 N m stall per wheel), the 0.060 m wheels and 11.6 kg, the four
wheels give at most about 31 N: enough for a 16 deg slope, not for a 4.5 cm
bump (on trek3 the front wheels get over it, the rear ones stall against it).
Measure the real stall torque (step 1) before relying on
ramps or bumps; a lower gear ratio or bigger motors may be needed.
