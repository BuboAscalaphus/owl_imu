from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    pkg_share = get_package_share_directory("owl_imu")

    params_stats = os.path.join(pkg_share, "config", "stationary.yaml")
    params_io = os.path.join(pkg_share, "config", "imu_topics.yaml")

    return LaunchDescription([
        Node(
            package="owl_imu",
            executable="imu_stationary_publisher",
            name="imu_stationary_publisher",
            output="screen",
            parameters=[params_io, params_stats],
        )
    ])
