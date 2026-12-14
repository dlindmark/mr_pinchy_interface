from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package_name = "bluerov_agx_adapter"
    config_path = Path(get_package_share_directory(package_name)) / "config" / "adapter.yaml"
    use_sim_time = LaunchConfiguration("use_sim_time")
    publish_tf = LaunchConfiguration("publish_tf")
    supervise_clock = LaunchConfiguration("supervise_clock")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="false",
            description="Use ROS simulation time",
        ),
        DeclareLaunchArgument("publish_tf", default_value="false", description="Publish odometry TF"),
        DeclareLaunchArgument("supervise_clock", default_value="false"),
        Node(
            package=package_name,
            executable="adapter_node",
            name=package_name,
            output="screen",
            parameters=[
                str(config_path),
                {
                    "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                    "publish_tf": ParameterValue(publish_tf, value_type=bool),
                    "supervise_clock": ParameterValue(supervise_clock, value_type=bool),
                },
            ],
        ),
    ])
