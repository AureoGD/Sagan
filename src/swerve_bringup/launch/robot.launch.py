"""Bring up the 4WS robot: ros2_control, swerve controller, robot model.

ros2 launch swerve_bringup robot.launch.py              # simulation (MuJoCo)
ros2 launch swerve_bringup robot.launch.py sim:=false   # real robot

Everything is the same in both cases except who answers on /swerve/low_cmd
and /swerve/low_state: the simulator (sim:=true) or swerve_driver.
Drive with /cmd_vel, e.g. ros2 run teleop_twist_keyboard teleop_twist_keyboard
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, RegisterEventHandler
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    description = get_package_share_directory("swerve_description")
    bringup = get_package_share_directory("swerve_bringup")
    with open(os.path.join(description, "urdf", "swerve.urdf")) as f:
        robot_description = f.read()
    controllers = os.path.join(bringup, "config", "controllers.yaml")

    sim = LaunchConfiguration("sim")
    use_sim_time = ParameterValue(sim, value_type=bool)

    args = [
        DeclareLaunchArgument("sim", default_value="true",
                              description="true: MuJoCo simulator; false: real robot"),
        DeclareLaunchArgument("world", default_value="empty",
                              description="simulator world: empty, obstacles, gaps or terrain"),
        DeclareLaunchArgument("ground", default_value="grass",
                              description="simulator ground: grass, dirt or checker"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="simulator without a window"),
        DeclareLaunchArgument("rviz", default_value="false", description="start RViz"),
        DeclareLaunchArgument("odom_tf", default_value="true",
                              description="controller publishes odom -> base_link "
                                          "(false when an EKF does)"),
    ]

    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("swerve_mujoco"), "launch", "sim.launch.py")),
        launch_arguments={"world": LaunchConfiguration("world"),
                          "ground": LaunchConfiguration("ground"),
                          "headless": LaunchConfiguration("headless")}.items(),
        condition=IfCondition(sim),
    )
    real_robot_note = LogInfo(
        msg="sim:=false: start swerve_driver for the real hardware (LowCmd/LowState).",
        condition=UnlessCondition(sim),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": use_sim_time}],
        output="screen",
    )
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        # The robot description comes from robot_state_publisher's topic.
        parameters=[{"use_sim_time": use_sim_time}, controllers,
                    PathJoinSubstitution([bringup, "config", PythonExpression(
                        ["'odom_tf_' + ('false' if '", LaunchConfiguration("odom_tf"),
                         "'.lower() == 'false' else 'true') + '.yaml'"])])],
        remappings=[("~/robot_description", "/robot_description")],
        output="screen",
        emulate_tty=True,
    )
    joint_state_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )
    swerve_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["swerve_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(bringup, "rviz", "robot.rviz")],
        parameters=[{"use_sim_time": use_sim_time}],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(args + [
        simulator,
        real_robot_note,
        robot_state_publisher,
        control_node,
        joint_state_spawner,
        # The swerve controller starts after the joint states are up.
        RegisterEventHandler(OnProcessExit(target_action=joint_state_spawner,
                                           on_exit=[swerve_spawner])),
        rviz,
    ])
