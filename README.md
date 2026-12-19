# KITTI 00 Scan Context / PGO ROS 2 workspace

ROS 2 workspace for playing KITTI point clouds, estimating odometry with KISS-ICP, and testing Scan Context loop closure with SC-PGO.

## Workspace contents

- `src/kitti_ros2_player`: KITTI point cloud player, launch files, and RViz configurations.
- `src/kiss-icp`: KISS-ICP source snapshot.
- `src/sc_pgo`: Scan Context and pose graph optimization source, including the current local loop-edge diagnostics and robust-kernel implementation.
- `results/`: selected experiment scripts and a compact queue-diagnosis report.

The KITTI dataset and generated maps/point clouds are intentionally kept outside Git. Place local data under `datasets/` and configure the player launch parameters for its path. Build artifacts, ROS logs, and generated trajectories are ignored.

## Build and run

From this workspace root, load the ROS 2 environment and build with your installed ROS 2 distribution:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

The launch files are under `src/kitti_ros2_player/launch/`. Check their arguments with `ros2 launch kitti_ros2_player <launch_file>.launch.py --show-args` before running; dataset paths and experiment parameters depend on the local setup.
