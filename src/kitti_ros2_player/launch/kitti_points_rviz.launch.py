from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    rviz_config = os.path.join(
        get_package_share_directory("kitti_ros2_player"),
        "rviz_cfg",
        "kitti_points_only.rviz",
    )
    return LaunchDescription([
        Node(
            package="rviz2",
            executable="rviz2",
            name="kitti_points_rviz",
            arguments=["-d", rviz_config],
            output="screen",
        )
    ])
