import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("nantrobot_pathfinding")
    default_params_file = os.path.join(pkg_share, "config", "path_planner_params.yaml")

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value=default_params_file,
        description="Chemin vers le fichier YAML de parametres de path_planner_node.",
    )

    planner_node = Node(
        package="nantrobot_pathfinding",
        executable="path_planner_node",
        name="path_planner_node",
        output="screen",
        parameters=[LaunchConfiguration("params_file")],
    )

    return LaunchDescription([
        params_file_arg,
        planner_node,
    ])
