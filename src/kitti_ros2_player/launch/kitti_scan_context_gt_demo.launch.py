import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


WORKSPACE = "/home/alice/loop_closure_ws"
SEQUENCE = "00"


def generate_launch_description():
    sequence_dir = os.path.join(
        WORKSPACE, "datasets/KITTI/data_odometry_color/dataset/sequences", SEQUENCE
    )
    lidar_dir = os.path.join(
        WORKSPACE, "datasets/KITTI/data_odometry_velodyne/dataset/sequences", SEQUENCE, "velodyne"
    )
    poses_file = os.path.join(
        WORKSPACE, "datasets/KITTI/data_odometry_poses/dataset/poses", f"{SEQUENCE}.txt"
    )
    calib_file = os.path.join(
        WORKSPACE, "datasets/KITTI/data_odometry_calib/dataset/sequences", SEQUENCE, "calib.txt"
    )

    args = [
        DeclareLaunchArgument("start_index", default_value="0"),
        DeclareLaunchArgument("end_index", default_value="-1"),
        DeclareLaunchArgument("playback_rate", default_value="1.0"),
        DeclareLaunchArgument("sc_loop_icp_queue_capacity", default_value="8"),
        DeclareLaunchArgument("sc_dist_thres", default_value="0.2"),
        DeclareLaunchArgument("robust_kernel", default_value="huber", choices=["none", "huber", "cauchy", "legacy_cauchy"]),
        DeclareLaunchArgument("sc_loop_legacy_schedule", default_value="false"),
        DeclareLaunchArgument("save_keyframe_scans", default_value="true"),
        DeclareLaunchArgument("loop_delta_translation_m", default_value="1.0"),
        DeclareLaunchArgument("loop_delta_rotation_rad", default_value="0.1"),
        DeclareLaunchArgument("use_rviz", default_value="true"),
        DeclareLaunchArgument(
            "save_directory",
            default_value=os.path.join(WORKSPACE, "results/kitti00_gt_isolation") + "/",
        ),
    ]

    player = Node(
        package="kitti_ros2_player",
        executable="kitti_cloud_player",
        name="kitti_cloud_player",
        output="screen",
        parameters=[{
            "lidar_dir": lidar_dir,
            "times_file": os.path.join(sequence_dir, "times.txt"),
            "topic": "/kitti/points_raw",
            "start_index": LaunchConfiguration("start_index"),
            "end_index": LaunchConfiguration("end_index"),
            "playback_rate": LaunchConfiguration("playback_rate"),
        }],
    )

    ground_truth = Node(
        package="kitti_ros2_player",
        executable="kitti_gt_odom.py",
        name="kitti_ground_truth_odometry",
        output="screen",
        parameters=[{
            "poses_file": poses_file,
            "times_file": os.path.join(sequence_dir, "times.txt"),
            "calib_file": calib_file,
            "cloud_topic": "/kitti/points_raw",
            "cloud_output_topic": "/kitti/points",
            "cloud_delay_ms": 50.0,
            "odom_topic": "/kiss/odometry",
            "frame_id": "map",
            "child_frame_id": "velodyne",
        }],
    )

    scan_context_pgo = Node(
        package="sc_pgo",
        executable="alaserPGO",
        name="alaserPGO",
        output="screen",
        additional_env={"LD_PRELOAD": "/lib/x86_64-linux-gnu/libusb-1.0.so.0"},
        parameters=[
            {"keyframe_meter_gap": 0.5},
            {"sc_dist_thres": LaunchConfiguration("sc_dist_thres")},
            {"sc_loop_icp_queue_capacity": ParameterValue(
                LaunchConfiguration("sc_loop_icp_queue_capacity"), value_type=int)},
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

    return LaunchDescription(args + [player, ground_truth, scan_context_pgo, rviz])
