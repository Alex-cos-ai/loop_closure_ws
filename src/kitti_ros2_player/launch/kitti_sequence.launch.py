from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            "lidar_dir",
            default_value="/home/alice/loop_closure_ws/datasets/KITTI/data_odometry_velodyne/dataset/sequences/00/velodyne",
            description="Directory containing KITTI Velodyne .bin frames",
        ),
        DeclareLaunchArgument(
            "times_file",
            default_value="/home/alice/loop_closure_ws/datasets/KITTI/data_odometry_color/dataset/sequences/00/times.txt",
            description="KITTI timestamps file matching the Velodyne sequence",
        ),
        DeclareLaunchArgument("topic", default_value="/kitti/points"),
        DeclareLaunchArgument("start_index", default_value="0"),
        DeclareLaunchArgument("end_index", default_value="-1"),
        DeclareLaunchArgument("playback_rate", default_value="1.0"),
    ]
    player = Node(
        package="kitti_ros2_player",
        executable="kitti_cloud_player",
        name="kitti_cloud_player",
        output="screen",
        parameters=[
            {
                "lidar_dir": LaunchConfiguration("lidar_dir"),
                "times_file": LaunchConfiguration("times_file"),
                "topic": LaunchConfiguration("topic"),
                "start_index": LaunchConfiguration("start_index"),
                "end_index": LaunchConfiguration("end_index"),
                "playback_rate": LaunchConfiguration("playback_rate"),
            }
        ],
    )
    return LaunchDescription(args + [player])
