import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = [
        DeclareLaunchArgument(
            "lidar_dir",
            default_value="/home/alice/loop_closure_ws/datasets/KITTI/data_odometry_velodyne/dataset/sequences/00/velodyne",
        ),
        DeclareLaunchArgument(
            "times_file",
            default_value="/home/alice/loop_closure_ws/datasets/KITTI/data_odometry_color/dataset/sequences/00/times.txt",
        ),
        DeclareLaunchArgument("start_index", default_value="0"),
        DeclareLaunchArgument("end_index", default_value="-1"),
        DeclareLaunchArgument("playback_rate", default_value="0.2"),
        DeclareLaunchArgument("sc_dist_thres", default_value="0.2"),
        DeclareLaunchArgument("robust_kernel", default_value="huber", choices=["none", "huber", "cauchy", "legacy_cauchy"]),
        DeclareLaunchArgument("sc_loop_legacy_schedule", default_value="false"),
        DeclareLaunchArgument("save_keyframe_scans", default_value="true"),
        DeclareLaunchArgument("loop_delta_translation_m", default_value="1.0"),
        DeclareLaunchArgument("loop_delta_rotation_rad", default_value="0.1"),
        DeclareLaunchArgument("kiss_voxel_size", default_value="1.0"),
        DeclareLaunchArgument("kiss_max_range", default_value="100.0"),
        DeclareLaunchArgument("kiss_max_num_iterations", default_value="500"),
        DeclareLaunchArgument("kiss_max_num_threads", default_value="4"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "save_directory",
            default_value="/home/alice/loop_closure_ws/results/kitti00/",
        ),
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
                "topic": "/kitti/points",
                "start_index": LaunchConfiguration("start_index"),
                "end_index": LaunchConfiguration("end_index"),
                "playback_rate": LaunchConfiguration("playback_rate"),
            }
        ],
    )

    odometry = Node(
        package="kiss_icp",
        executable="kiss_icp_node",
        name="kiss_icp_node",
        output="screen",
        parameters=[
            {
                "publish_debug_clouds": False,
                # KITTI odometry .bin files contain XYZI only, without a
                # per-point timestamp field needed for scan deskewing.
                "deskew": False,
                "voxel_size": LaunchConfiguration("kiss_voxel_size"),
                "max_range": LaunchConfiguration("kiss_max_range"),
                "max_num_iterations": LaunchConfiguration("kiss_max_num_iterations"),
                "max_num_threads": LaunchConfiguration("kiss_max_num_threads"),
            }
        ],
        remappings=[
            ("pointcloud_topic", "/kitti/points"),
            ("kiss/odometry", "/kiss/odometry"),
        ],
    )

    scan_context_pgo = Node(
        package="sc_pgo",
        executable="alaserPGO",
        name="alaserPGO",
        output="screen",
        additional_env={
            # /opt/MVS ships an older libusb that shadows the system library
            # required by the PCL build used by SC-PGO.
            "LD_PRELOAD": "/lib/x86_64-linux-gnu/libusb-1.0.so.0",
        },
        parameters=[
            {"keyframe_meter_gap": 0.5},
            {"sc_dist_thres": LaunchConfiguration("sc_dist_thres")},
            {"robust_kernel": ParameterValue(LaunchConfiguration("robust_kernel"), value_type=str)},
            {"sc_loop_legacy_schedule": ParameterValue(
                LaunchConfiguration("sc_loop_legacy_schedule"), value_type=bool)},
            {"save_keyframe_scans": ParameterValue(
                LaunchConfiguration("save_keyframe_scans"), value_type=bool)},
            {"loop_delta_translation_m": ParameterValue(
                LaunchConfiguration("loop_delta_translation_m"), value_type=float)},
            {"loop_delta_rotation_rad": ParameterValue(
                LaunchConfiguration("loop_delta_rotation_rad"), value_type=float)},
            {"sc_max_radius": 80.0},
            {"mapviz_filter_size": 0.2},
            {"save_directory": LaunchConfiguration("save_directory")},
            {"publish_tf": False},
            {"use_current_stamp_for_aft_pgo_odom": False},
        ],
        remappings=[
            ("/aft_mapped_to_init", "/kiss/odometry"),
            ("/velodyne_cloud_registered_local", "/kitti/points"),
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )

    rviz_config = os.path.join(
        get_package_share_directory("kitti_ros2_player"),
        "rviz_cfg",
        "kitti_scan_context_minimal.rviz",
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        condition=IfCondition(LaunchConfiguration("use_rviz")),
    )

    return LaunchDescription(args + [player, odometry, scan_context_pgo, rviz])
