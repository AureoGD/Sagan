"""Autonomous navigation of the 4WS robot: robot + SLAM + Nav2.

ros2 launch swerve_navigation navigation.launch.py world:=obstacles   # simulation
ros2 launch swerve_navigation navigation.launch.py sim:=false         # real robot

Then click "2D Goal Pose" in RViz (or send a NavigateToPose action).

Two modes:
  mode:=mapping (default)  SLAM builds a new map; the global costmap is a
                           32 m window built from the lidar.
  mode:=localization map:=~/maps/arena [start_pose:="x y yaw"]
                           slam_toolbox localizes on a saved pose graph
                           (save_map.py); the global costmap starts from
                           the saved map (static layer) + live lidar.
                           start_pose: where the robot is put, in the map
                           frame (default: where the mapping started).

Pipeline:
  /odom (wheels) + /unilidar/imu --gyro_bias_filter--> EKF --> odom->base_link
  /unilidar/cloud --cloud_deskew--> /unilidar/cloud_deskewed --pointcloud_to_laserscan--> /scan --slam_toolbox--> /map, map->odom
  Nav2 (SmacPlanner2D + MPPI Omni) --> /cmd_vel --> swerve_controller
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    nav = get_package_share_directory("swerve_navigation")
    bringup = get_package_share_directory("swerve_bringup")
    nav2_bringup = get_package_share_directory("nav2_bringup")

    sim = LaunchConfiguration("sim")
    use_sim_time = ParameterValue(sim, value_type=bool)

    args = [
        DeclareLaunchArgument("sim", default_value="true",
                              description="true: MuJoCo simulator; false: real robot"),
        DeclareLaunchArgument("world", default_value="obstacles",
                              description="simulator world: empty, obstacles, gaps or terrain"),
        DeclareLaunchArgument("ground", default_value="grass",
                              description="simulator ground: grass, dirt or checker"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="simulator without a window"),
        DeclareLaunchArgument("rviz", default_value="true", description="start RViz"),
        DeclareLaunchArgument("nav2_params",
                              default_value=os.path.join(nav, "config", "nav2_params.yaml"),
                              description="Nav2 parameter file"),
        DeclareLaunchArgument("slam_params",
                              default_value=os.path.join(nav, "config", "slam_toolbox.yaml"),
                              description="slam_toolbox parameter file"),
        DeclareLaunchArgument("mode", default_value="mapping",
                              description="mapping (new map) or localization (saved map)"),
        DeclareLaunchArgument("map", default_value="",
                              description="saved map path without extension (localization)"),
        DeclareLaunchArgument("start_pose", default_value="0 0 0",
                              description="robot pose in the saved map at start: 'x y yaw'"),
        DeclareLaunchArgument("level", default_value="false",
                              description="level the lidar cloud with the IMU tilt: for rough "
                                          "outdoor ground; costs some accuracy on flat floors"),
    ]

    # Robot: simulator or real hardware, ros2_control, swerve controller.
    robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "robot.launch.py")),
        launch_arguments={"sim": sim,
                          "world": LaunchConfiguration("world"),
                          "ground": LaunchConfiguration("ground"),
                          "headless": LaunchConfiguration("headless"),
                          "rviz": "false",
                          "odom_tf": "false"}.items(),  # the EKF publishes it
    )

    # Motion correction of the L1 cloud; everything below uses the result.
    deskew = Node(
        package="swerve_navigation",
        executable="cloud_deskew.py",
        name="cloud_deskew",
        parameters=[{"use_sim_time": use_sim_time,
                     "level": ParameterValue(LaunchConfiguration("level"), value_type=bool)}],
        remappings=[("cloud_in", "/unilidar/cloud"), ("cloud_out", "/unilidar/cloud_deskewed"),
                    ("odom", "/odometry/filtered"), ("imu", "/unilidar/imu")],
        output="screen",
    )

    cloud_to_scan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        parameters=[os.path.join(nav, "config", "pointcloud_to_laserscan.yaml"),
                    {"use_sim_time": use_sim_time}],
        remappings=[("cloud_in", "/unilidar/cloud_deskewed"), ("scan", "/scan")],
        output="screen",
    )

    gyro_bias = Node(
        package="swerve_navigation",
        executable="gyro_bias_filter.py",
        name="gyro_bias_filter",
        parameters=[{"use_sim_time": use_sim_time}],
        remappings=[("imu", "/unilidar/imu"), ("odom", "/odom"),
                    ("imu_corrected", "/imu/gyro_corrected")],
        output="screen",
    )

    ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_filter_node",
        parameters=[os.path.join(nav, "config", "ekf.yaml"), {"use_sim_time": use_sim_time}],
        output="screen",
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(nav, "rviz", "navigation.rviz")],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("rviz")),
        output="log",
    )

    return LaunchDescription(args + [
        # Scoped: the arguments given to the included launch (rviz:=false,
        # odom_tf:=false) must not leak back into this file.
        GroupAction([robot], scoped=True),
        gyro_bias,
        ekf,
        deskew,
        cloud_to_scan,
        OpaqueFunction(function=slam_and_nav2, args=[nav, nav2_bringup, use_sim_time, sim]),
        rviz,
    ])


def slam_and_nav2(context, nav, nav2_bringup, use_sim_time, sim):
    """slam_toolbox and Nav2 for the chosen mode."""
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in ("mapping", "localization"):
        raise RuntimeError(f"mode must be mapping or localization, not {mode!r}")
    map_path = os.path.expanduser(LaunchConfiguration("map").perform(context))
    if map_path.endswith((".posegraph", ".data", ".yaml", ".pgm")):
        map_path = os.path.splitext(map_path)[0]
    if mode == "localization":
        if not map_path or not os.path.exists(map_path + ".posegraph"):
            raise RuntimeError(f"mode:=localization needs map:=<path> with {map_path}.posegraph "
                               "(save one with save_map.py)")
        x, y, yaw = (float(v) for v in LaunchConfiguration("start_pose").perform(context).split())
        slam = Node(
            package="slam_toolbox",
            executable="localization_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[LaunchConfiguration("slam_params"),
                        {"use_sim_time": use_sim_time, "mode": "localization",
                         "map_file_name": map_path, "map_start_pose": [x, y, yaw]}],
            output="screen",
        )
    else:
        slam = Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[LaunchConfiguration("slam_params"), {"use_sim_time": use_sim_time}],
            output="screen",
        )

    # Nav2 parameters: the file, plus our behavior trees and, with a saved
    # map, a static layer in a map-sized global costmap.
    with open(LaunchConfiguration("nav2_params").perform(context)) as f:
        params = yaml.safe_load(f)
    bt = params["bt_navigator"]["ros__parameters"]
    bt["default_nav_to_pose_bt_xml"] = os.path.join(nav, "behavior_trees", "navigate_to_pose.xml")
    bt["default_nav_through_poses_bt_xml"] = os.path.join(nav, "behavior_trees",
                                                          "navigate_through_poses.xml")
    extra = []
    if mode == "localization":
        gc = params["global_costmap"]["global_costmap"]["ros__parameters"]
        gc["rolling_window"] = False
        gc.pop("width", None)
        gc.pop("height", None)
        gc["plugins"] = ["static_layer"] + gc["plugins"]
        gc["static_layer"] = {"plugin": "nav2_costmap_2d::StaticLayer",
                              "map_subscribe_transient_local": True}
        # plan_route.py writes <map>_clean.yaml: the saved map without specks
        # and without what lies in the field's clear zones (traces of moving
        # obstacles). Nav2 plans on it; slam_toolbox localizes on the full
        # pose graph. The live lidar still marks the moving obstacles.
        clean = map_path + "_clean.yaml"
        if os.path.exists(clean):
            gc["static_layer"]["map_topic"] = "/map_clean"
            extra = [
                Node(package="nav2_map_server", executable="map_server", name="map_clean_server",
                     parameters=[{"use_sim_time": use_sim_time, "yaml_filename": clean,
                                  "topic_name": "map_clean", "frame_id": "map"}],
                     output="screen"),
                Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                     name="lifecycle_manager_map_clean",
                     parameters=[{"use_sim_time": use_sim_time, "autostart": True,
                                  "node_names": ["map_clean_server"]}],
                     output="screen"),
            ]
    out = os.path.join(tempfile.gettempdir(), f"sagan_nav2_{mode}_{os.getpid()}.yaml")
    with open(out, "w") as f:
        yaml.safe_dump(params, f)

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup, "launch", "navigation_launch.py")),
        launch_arguments={"use_sim_time": sim, "params_file": out, "autostart": "true"}.items(),
    )
    # Nav2 waits for the controller, odometry and the first map.
    return [slam] + extra + [TimerAction(period=5.0, actions=[GroupAction([nav2], scoped=True)])]
