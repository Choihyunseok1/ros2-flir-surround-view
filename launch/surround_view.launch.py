from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("surround_view"), "config", "vehicle.yaml"]
    )
    config_arg = DeclareLaunchArgument(
        "config", default_value=default_config, description="Surround-view YAML config"
    )
    node = Node(
        package="surround_view",
        executable="surround-ros",
        name="surround_view",
        output="screen",
        parameters=[{"config": LaunchConfiguration("config")}],
    )
    return LaunchDescription([config_arg, node])
