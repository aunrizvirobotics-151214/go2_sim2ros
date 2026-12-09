import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_config = os.path.join(
        get_package_share_directory("go2_policy"), "config", "go2_flat_e001.yaml")

    config_arg = DeclareLaunchArgument(
        "config",
        default_value=default_config,
        description="Policy parameter file (model path, joint names, standing pose)")
    sim_time_arg = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Follow /clock from a simulator instead of the computer clock")        

    policy_node = Node(
        package="go2_policy",
        executable="policy_node",
        name="policy_node",
        parameters=[
            LaunchConfiguration("config"),
            {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)},
        ],
        output="screen",
    )

    return LaunchDescription([config_arg, sim_time_arg, policy_node])