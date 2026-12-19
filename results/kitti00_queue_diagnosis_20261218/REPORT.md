# KITTI 00 queue diagnosis: SC=0.15, robust_kernel=none

GT-aligned RMSE uses the benchmark's existing KITTI timestamps and Velodyne calibration. All runs reached frame 4540.

| Run | playback_rate | queue capacity | Translation RMSE (m) | Rotation RMSE (deg) | accepted loop edges | actual candidates dropped | rate-limited warning lines |
|---|---:|---:|---:|---:|---:|---:|---:|
| Original comparison | 1.0 | 8 | 12.279 | 3.510 | 92 | 95 | 9 |
| A: slower playback | 0.5 | 8 | 16.694 | 5.196 | 118 | 68 | 8 |
| B: larger queue | 1.0 | 64 | 101.861 | 47.193 | 87 | 0 | 0 |

## Interpretation

The experiment does **not** establish that the 12.280 m result was caused by queue drops. B eliminated overflow drops, but RMSE rose to 101.861 m / 47.193 degrees. A still dropped 68 candidates and got 16.694 m. Queue overflow is real and changes which candidate set reaches ICP, but it is not sufficient to explain the RMSE: accepted edge sets vary substantially across runs.

Accepted-edge set intersections: original∩A=22, original∩B=19, A∩B=11. Keyframe counts: original=4195, A=4196, B=4194; keyframe ID lists are not identical. This means playback rate and queue capacity were not the only effective source of variation in the resulting graph; callback scheduling/detection order and ICP outcomes also differed.

The original per-candidate queue-full warning does not log candidate IDs, so it is impossible to name which specific original candidates were dropped. `edge_set_diff.csv` instead marks each edge that actually entered each graph. In particular, “present in A/B but absent in original” is not proof it was dropped in original; it may never have been detected or may have failed ICP.

## Code change for B

Added ROS parameter `sc_loop_icp_queue_capacity`, default 8, to `src/sc_pgo/src/laserPosegraphOptimization.cpp`; exposed launch argument in `src/kitti_ros2_player/launch/kitti_scan_context_gt_demo.launch.py`. B passed `sc_loop_icp_queue_capacity:=64`. Restore the default by omitting the argument or passing `sc_loop_icp_queue_capacity:=8`. No Scan Context, ICP validation, odometry factor, or robust-kernel logic was changed for this experiment.

Build completed: `colcon build --packages-select sc_pgo kitti_ros2_player --symlink-install` (SC-PGO emitted existing Eigen/PCL compiler warnings; both packages finished).

## Files

- `sc015_none_rate05/launch.log`, `loop_edges.csv`
- `sc015_none_queue64/launch.log`, `loop_edges.csv`, `comparison_summary.json`
- `sc015_none_queue64/edge_set_diff.csv`
