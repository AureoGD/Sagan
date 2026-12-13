"""Autonomous navigation of the 4WS robot: robot + SLAM + Nav2.

ros2 launch swerve_navigation navigation.launch.py world:=obstacles   # simulation
ros2 launch swerve_navigation navigation.launch.py sim:=false         # real robot

Then click "2D Goal Pose" in RViz (or send a NavigateToPose action).

Pipeline:
  /odom (wheels) + /unilidar/imu --gyro_bias_filter--> EKF --> odom->base_link
  /unilidar/cloud --pointcloud_to_laserscan--> /scan --slam_toolbox--> /map, map->odom
  Nav2 (SmacPlanner2D + MPPI Omni) --> /cmd_vel --> swerve_controller
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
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
                              description="simulator world: empty or obstacles"),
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

    cloud_to_scan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        parameters=[os.path.join(nav, "config", "pointcloud_to_laserscan.yaml"),
                    {"use_sim_time": use_sim_time}],
        remappings=[("cloud_in", "/unilidar/cloud"), ("scan", "/scan")],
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

    slam = Node(
        package="slam_toolbox",
        executable="async_slam_toolbox_node",
        name="slam_toolbox",
        parameters=[LaunchConfiguration("slam_params"), {"use_sim_time": use_sim_time}],
        output="screen",
    )

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_bringup, "launch", "navigation_launch.py")),
        launch_arguments={"use_sim_time": sim,
                          "params_file": LaunchConfiguration("nav2_params"),
                          "autostart": "true"}.items(),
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
        cloud_to_scan,
        slam,
        # Nav2 waits for the controller, odometry and the first map.
        TimerAction(period=5.0, actions=[GroupAction([nav2], scoped=True)]),
        rviz,
    ])
