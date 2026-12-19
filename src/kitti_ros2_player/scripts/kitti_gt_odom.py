#!/usr/bin/env python3
"""Publish KITTI ground-truth Velodyne odometry synchronized to each cloud."""

import math
import time
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from sensor_msgs.msg import PointCloud2


def read_matrix_3x4(path, key=None):
    with open(path, "r", encoding="utf-8") as stream:
        for line in stream:
            parts = line.split()
            if key is not None:
                if not parts or parts[0] != f"{key}:":
                    continue
                parts = parts[1:]
            try:
                values = [float(value) for value in parts]
            except ValueError:
                continue
            if len(values) == 12:
                return [values[0:4], values[4:8], values[8:12], [0.0, 0.0, 0.0, 1.0]]
    raise ValueError(f"Could not read a 3x4 matrix from {path}")


def multiply(a, b):
    return [
        [sum(a[r][k] * b[k][c] for k in range(4)) for c in range(4)]
        for r in range(4)
    ]


def quaternion_from_rotation(m):
    trace = m[0][0] + m[1][1] + m[2][2]
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        return ((m[2][1] - m[1][2]) / s,
                (m[0][2] - m[2][0]) / s,
                (m[1][0] - m[0][1]) / s,
                0.25 * s)
    if m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0
        return (0.25 * s, (m[0][1] + m[1][0]) / s,
                (m[0][2] + m[2][0]) / s, (m[2][1] - m[1][2]) / s)
    if m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0
        return ((m[0][1] + m[1][0]) / s, 0.25 * s,
                (m[1][2] + m[2][1]) / s, (m[0][2] - m[2][0]) / s)
    s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0
    return ((m[0][2] + m[2][0]) / s,
            (m[1][2] + m[2][1]) / s, 0.25 * s,
            (m[1][0] - m[0][1]) / s)


class KittiGroundTruthOdom(Node):
    def __init__(self):
        super().__init__("kitti_ground_truth_odometry")
        self.declare_parameter("poses_file", "")
        self.declare_parameter("times_file", "")
        self.declare_parameter("calib_file", "")
        self.declare_parameter("cloud_topic", "/kitti/points_raw")
        self.declare_parameter("cloud_output_topic", "/kitti/points")
        self.declare_parameter("cloud_delay_ms", 50.0)
        self.declare_parameter("odom_topic", "/kiss/odometry")
        self.declare_parameter("frame_id", "map")
        self.declare_parameter("child_frame_id", "velodyne")

        poses_path = self.get_parameter("poses_file").value
        times_path = self.get_parameter("times_file").value
        calib_path = self.get_parameter("calib_file").value
        with open(poses_path, "r", encoding="utf-8") as stream:
            camera_poses = [read_pose_line(line) for line in stream if line.strip()]
        with open(times_path, "r", encoding="utf-8") as stream:
            times = [float(line.strip()) for line in stream if line.strip()]
        if len(camera_poses) != len(times):
            raise ValueError(f"pose/time count mismatch: {len(camera_poses)} vs {len(times)}")

        camera_from_velodyne = read_matrix_3x4(calib_path, "Tr")
        self.pose_by_stamp = {}
        for seconds, camera_pose in zip(times, camera_poses):
            stamp_ns = int(math.floor(seconds * 1_000_000_000.0 + 0.5))
            # KITTI Tr maps Velodyne coordinates into the camera frame, so
            # T_world_velodyne = T_world_camera * T_camera_velodyne.
            self.pose_by_stamp[stamp_ns] = multiply(camera_pose, camera_from_velodyne)

        self.frame_id = self.get_parameter("frame_id").value
        self.child_frame_id = self.get_parameter("child_frame_id").value
        self.publisher = self.create_publisher(
            Odometry, self.get_parameter("odom_topic").value, 100
        )
        self.cloud_publisher = self.create_publisher(
            PointCloud2, self.get_parameter("cloud_output_topic").value, 100
        )
        self.cloud_delay_ns = int(self.get_parameter("cloud_delay_ms").value * 1e6)
        self.pending_clouds = deque()
        self.clouds_republished = 0
        self.cloud_delay_timer = self.create_timer(0.005, self.publish_ready_clouds)
        cloud_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=100,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
        )
        self.subscription = self.create_subscription(
            PointCloud2,
            self.get_parameter("cloud_topic").value,
            self.on_cloud,
            cloud_qos,
        )
        self.count = 0
        self.get_logger().info(
            f"Loaded {len(self.pose_by_stamp)} KITTI ground-truth poses; "
            "publishing exact-stamp Velodyne poses for incoming clouds"
        )

    def publish_ready_clouds(self):
        now = time.monotonic_ns()
        while self.pending_clouds and self.pending_clouds[0][0] <= now:
            _, cloud = self.pending_clouds.popleft()
            self.cloud_publisher.publish(cloud)
            self.clouds_republished += 1

    def on_cloud(self, cloud):
        stamp_ns = cloud.header.stamp.sec * 1_000_000_000 + cloud.header.stamp.nanosec
        matrix = self.pose_by_stamp.get(stamp_ns)
        if matrix is None:
            self.get_logger().warning(
                f"No KITTI ground-truth pose for cloud stamp "
                f"{cloud.header.stamp.sec}.{cloud.header.stamp.nanosec:09d}"
            )
            return

        odom = Odometry()
        odom.header = cloud.header
        odom.header.frame_id = self.frame_id
        odom.child_frame_id = self.child_frame_id
        odom.pose.pose.position.x = matrix[0][3]
        odom.pose.pose.position.y = matrix[1][3]
        odom.pose.pose.position.z = matrix[2][3]
        qx, qy, qz, qw = quaternion_from_rotation(matrix)
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        self.publisher.publish(odom)
        # Give SC-PGO time to receive this odometry before forwarding its cloud.
        # Its current queue matcher can otherwise pair a cloud with a later pose.
        self.pending_clouds.append((time.monotonic_ns() + self.cloud_delay_ns, cloud))
        self.count += 1
        if self.count == 1 or self.count % 500 == 0:
            self.get_logger().info(f"Published ground-truth odometry for {self.count} clouds")


def read_pose_line(line):
    values = [float(value) for value in line.split()]
    if len(values) != 12:
        raise ValueError("Each KITTI pose line must contain 12 values")
    return [values[0:4], values[4:8], values[8:12], [0.0, 0.0, 0.0, 1.0]]


def main():
    rclpy.init()
    node = KittiGroundTruthOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info(
            f"Ground-truth odometry published for {node.count} clouds; "
            f"clouds forwarded={node.clouds_republished}, "
            f"pending={len(node.pending_clouds)}"
        )
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        finally:
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
