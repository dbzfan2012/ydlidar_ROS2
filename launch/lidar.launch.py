from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("ydlidar")
    default_params = PathJoinSubstitution([package_share, "config", "ydlidar.yaml"])

    car_name = LaunchConfiguration("car_name")
    tf_prefix = LaunchConfiguration("tf_prefix")
    params_file = LaunchConfiguration("params_file")

    return LaunchDescription([
        DeclareLaunchArgument("car_name", default_value="car"),
        DeclareLaunchArgument("tf_prefix", default_value=[car_name, "/"]),
        DeclareLaunchArgument("params_file", default_value=default_params),
        Node(
            package="ydlidar",
            executable="ydlidar_node",
            name="ydlidar_node",
            output="screen",
            respawn=True,
            namespace=car_name,
            parameters=[
                params_file,
                {"frame_id": [tf_prefix, "laser_link"]},
            ],
        ),
    ])
