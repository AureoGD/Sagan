"""Start the MuJoCo simulator of the swerve robot.

ros2 launch swerve_mujoco sim.launch.py ground:=dirt headless:=false world:=obstacles
Parameters come from config/sim.yaml; the arguments below override them.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = os.path.join(get_package_share_directory("swerve_mujoco"), "config", "sim.yaml")
    models = os.path.join(get_package_share_directory("swerve_description"), "models")
    args = [
        DeclareLaunchArgument("world", default_value="empty",
                              description="empty (grass field), obstacles, gaps (60 cm "
                                          "openings) or terrain (grass/dirt/rock): "
                                          "swerve_description/models/scene_<world>.xml"),
        DeclareLaunchArgument("ground", default_value="grass",
                              description="grass, dirt or checker"),
        DeclareLaunchArgument("headless", default_value="false",
                              description="true = physics only, no window"),
        DeclareLaunchArgument("real_time_factor", default_value="1.0"),
        DeclareLaunchArgument("params_file", default_value=config,
                              description="simulator and actuator parameters"),
    ]
    sim = Node(
        package="swerve_mujoco",
        executable="swerve_mujoco_node",
        name="swerve_mujoco",
        output="screen",
        emulate_tty=True,
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "model_file": PythonExpression([
                    "'", models, "/scene.xml' if '", LaunchConfiguration("world"),
                    "' == 'empty' else '", models, "/scene_' + '", LaunchConfiguration("world"),
                    "' + '.xml'"]),
                "ground": LaunchConfiguration("ground"),
                "headless": ParameterValue(LaunchConfiguration("headless"), value_type=bool),
                "real_time_factor": ParameterValue(LaunchConfiguration("real_time_factor"),
                                                   value_type=float),
            },
        ],
    )
    return LaunchDescription(args + [sim])
