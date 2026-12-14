"""ROS-side bringup for the separately launched native AGX simulator."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


VEHICLE = "/BlueROV2_Heavy"
COMMAND = f"{VEHICLE}/mr_pinchy/cmd_vel"
BODY_FRAME = f"{VEHICLE[1:]}/base_link"


def package_file(package, directory, file):
    return PathJoinSubstitution([FindPackageShare(package), directory, file])


def generate_launch_description():
    interface = "mr_pinchy_interface"
    sitl_config = LaunchConfiguration("sitl_config")
    return LaunchDescription([
        DeclareLaunchArgument(
            "sitl_config",
            default_value=package_file("bluerov_sitl", "config", "bluerov2_heavy.yaml"),
        ),
        DeclareLaunchArgument("waypoint", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument(
            "flight_mode", default_value="manual", choices=["manual", "stabilize"],
            description="Initial SITL mode. From manual, switch after the first IMU sample.",
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_file("bluerov_agx_adapter", "launch", "adapter.launch.py")
            ),
            launch_arguments={"publish_tf": "true", "supervise_clock": "true"}.items(),
        ),
        Node(
            package=interface, executable="bluerov_agx_sitl", name="bluerov_sitl",
            parameters=[sitl_config, {
                "use_sim_time": False,
                "flight_mode": ParameterValue(LaunchConfiguration("flight_mode"), value_type=str),
            }],
            output="screen",
        ),
        Node(
            package=interface, executable="bluerov2_vel_rc", name="bluerov2_vel_rc_node_sim",
            parameters=[{
                "use_sim_time": False, "rc_topic": f"{VEHICLE}/mavros/rc/override",
                "cmd_topic": COMMAND, "input_is_flu": True,
            }],
            output="screen",
        ),
        Node(
            package=interface, executable="bluerov2_wp_ctrl", name="bluerov2_wp_ctrl_sim",
            condition=IfCondition(LaunchConfiguration("waypoint")),
            parameters=[
                package_file(interface, "config", "bluerov2_wp_ctrl.yaml"),
                {
                    "use_sim_time": True, "odom_topic": f"{VEHICLE}/odom_gt",
                    "cmd_topic": COMMAND, "base_link_frame": BODY_FRAME,
                    "cancel_on_clock_reset": True,
                },
            ],
            output="screen",
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="agx_tank_frame", arguments=["--frame-id", "map", "--child-frame-id", "tank_base"],
        ),
        # Match the OpenPLX sensor mounts. The camera child uses ROS optical axes.
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="agx_camera_frame", arguments=[
                "--frame-id", BODY_FRAME, "--child-frame-id", f"{VEHICLE[1:]}/camera_optical_frame",
                "--x", "0.225", "--z", "0.0655",
                "--qx", "-0.5", "--qy", "0.5", "--qz", "-0.5", "--qw", "0.5",
            ],
        ),
        Node(
            package="tf2_ros", executable="static_transform_publisher",
            name="agx_sonar_frame", arguments=[
                "--frame-id", BODY_FRAME, "--child-frame-id", f"{VEHICLE[1:]}/3d_sonar_link",
                "--x", "0.275", "--z", "0.11",
            ],
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                package_file(interface, "launch", "bluerov2_tank_rviz.launch.py")
            ),
            launch_arguments={"use_sim_time": "true"}.items(),
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ])
