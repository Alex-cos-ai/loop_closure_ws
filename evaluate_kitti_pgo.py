#!/usr/bin/env python3

from pathlib import Path
import numpy as np


WORKSPACE = Path("/home/alice/loop_closure_ws")
RESULT_DIR = WORKSPACE / "results/kitti00_full"

GT_POSES = (
    WORKSPACE
    / "datasets/KITTI/data_odometry_poses/dataset/poses/00.txt"
)

ODOM_POSES = RESULT_DIR / "odom_poses.txt"
PGO_POSES = RESULT_DIR / "optimized_poses.txt"
TIMES = RESULT_DIR / "times.txt"


def read_kitti_poses(path):
    poses = []
    with open(path, "r") as f:
        for line in f:
            values = [float(x) for x in line.split()]
            if len(values) != 12:
                continue

            T = np.eye(4)
            T[:3, :4] = np.asarray(values).reshape(3, 4)
            poses.append(T)

    return poses


def read_times(path):
    values = []

    if not path.exists():
        return values

    with open(path, "r") as f:
        for line in f:
            line = line.strip()
            if line:
                values.append(float(line))

    return values


def translation_errors(estimates, ground_truth):
    errors = []

    for estimate, truth in zip(estimates, ground_truth):
        errors.append(np.linalg.norm(estimate[:3, 3] - truth[:3, 3]))

    return np.asarray(errors)


def align_first_pose(poses):
    if not poses:
        return poses

    first_inverse = np.linalg.inv(poses[0])
    return [first_inverse @ pose for pose in poses]


def main():
    gt = read_kitti_poses(GT_POSES)
    odom = read_kitti_poses(ODOM_POSES)
    pgo = read_kitti_poses(PGO_POSES)
    times = read_times(TIMES)

    count = min(len(gt), len(odom), len(pgo), len(times))

    if count == 0:
        raise RuntimeError("没有找到可评估的位姿数据")

    gt = gt[:count]
    odom = odom[:count]
    pgo = pgo[:count]

    gt = align_first_pose(gt)
    odom = align_first_pose(odom)
    pgo = align_first_pose(pgo)

    odom_errors = translation_errors(odom, gt)
    pgo_errors = translation_errors(pgo, gt)

    print(f"评估关键帧数量: {count}")
    print()
    print("KISS-ICP 原始里程计:")
    print(f"  平均平移误差: {odom_errors.mean():.4f} m")
    print(f"  最大平移误差: {odom_errors.max():.4f} m")
    print(f"  末帧平移误差: {odom_errors[-1]:.4f} m")
    print()
    print("SC-PGO 优化后:")
    print(f"  平均平移误差: {pgo_errors.mean():.4f} m")
    print(f"  最大平移误差: {pgo_errors.max():.4f} m")
    print(f"  末帧平移误差: {pgo_errors[-1]:.4f} m")
    print()
    print("误差变化:")
    print(f"  平均误差变化: {pgo_errors.mean() - odom_errors.mean():.4f} m")
    print(f"  末帧误差变化: {pgo_errors[-1] - odom_errors[-1]:.4f} m")


if __name__ == "__main__":
    main()
