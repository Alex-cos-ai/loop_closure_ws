# KITTI 00 Scan Context 回环检测与位姿图优化（ROS 2）

这是一个 ROS 2 工作区，用 KITTI 00 点云演示 Scan Context 回环检测与 SC-PGO 位姿图优化。当前真值隔离实验用 KITTI 真值里程计作为输入，主要用于观察回环边对轨迹和累计点云地图的影响。

## RViz 点云效果对比

下图左右两侧是 KITTI 00 同一路段的累计点云与绿色轨迹可视化。左侧对应当前代码中的默认启动参数；右侧对应本文给出的严格几何门限配置。右侧的路面和建筑轮廓在截图中更集中，轨迹转弯处也更规整，适合观察该门限配置下的建图效果。

![左：当前代码默认配置；右：legacy Cauchy(0.3) 与严格几何门限配置](docs/images/kitti00_loop_closure_comparison.png)

### 两侧配置

| 项目 | 左图：当前代码默认值 | 右图：指定 RViz 实验配置 |
|---|---|---|
| Scan Context 距离阈值 | 0.20 | 0.15 |
| 回环鲁棒核 | Huber（平移/旋转分块） | 整体 6 维 `legacy_cauchy`，delta=0.3 |
| 几何一致性门限 | 2.0 m / 0.10 rad | 1.0 m / 0.05 rad |
| 播放范围 / 速率 | launch 默认值 | 帧 0–4540，1.0× |
| 回环候选队列 | 8 | 8 |
| RViz / 保存关键帧点云 | 开 / 开 | 开 / 开 |

> 左侧参数取自当前 `kitti_scan_context_gt_demo.launch.py` 的默认值。两侧截图用于直观看同一路段地图形态；截图本身不提供独立的误差测量。

### 右图配置的量化结果

与右图算法参数相同的严格门限实验记录为：平移 RMSE **1.070 m**、旋转 RMSE **0.173°**；检测到 211 个候选、入队并处理 160 个、插入 14 条回环边，几何门限拒绝 143 条，ICP 拒绝 3 条，队列丢弃 51 个候选，结束时 pending=0。

这组数据说明严格门限下累计地图更规整，且相较整体 Cauchy(0.3) 不加门限的 4.497 m / 0.991° 有改善。它仍高于 1 m；同时只插入 14 条边，不能单凭该次结果区分改善来自排除错误边，还是回环约束减少。实验统计来自无 RViz 的对应运行；打开 RViz 并保存扫描主要用于显示和落盘点云，不应把截图当作新的 RMSE 复测。运行调度有差异时，候选及最终边集合也可能变化。

## 复现右图配置

在工作区根目录加载 ROS 2 环境，然后启动 KITTI 真值输入、SC-PGO 与 RViz：

```bash
cd ~/loop_closure_ws
source install/setup.bash

ROS_DOMAIN_ID=61 ROS_LOCALHOST_ONLY=1 OMP_THREAD_LIMIT=4 \
ros2 launch kitti_ros2_player kitti_scan_context_gt_demo.launch.py \
  start_index:=0 \
  end_index:=4540 \
  playback_rate:=1.0 \
  use_rviz:=true \
  sc_dist_thres:=0.15 \
  robust_kernel:=legacy_cauchy \
  legacy_cauchy_delta:=0.3 \
  loop_gate_translation_m:=1.0 \
  loop_gate_rotation_rad:=0.05 \
  sc_loop_legacy_schedule:=false \
  sc_loop_icp_queue_capacity:=8 \
  save_keyframe_scans:=true \
  save_directory:=/home/alice/loop_closure_ws/experiments/kitti00_legacy_cauchy_repro_20261219/geometry_gate_20261219/gate_1p0m_0p05rad_rviz/
```

`source install/setup.bash` 只加载当前工作区环境。`save_keyframe_scans:=true` 会将关键帧点云写入 `save_directory`，用于保存/查看累计地图；它不是回环核或几何门限参数。检查可用 launch 参数：

```bash
ros2 launch kitti_ros2_player kitti_scan_context_gt_demo.launch.py --show-args
```

## 参数怎么影响效果

- `sc_dist_thres` 控制 Scan Context 候选筛选距离。它改变进入后续 ICP 验证的候选集合；调小不保证 RMSE 单调下降。
- `robust_kernel` 与 `legacy_cauchy_delta` 控制已加入位姿图的回环边如何影响优化。历史约 4.258 m 的配置是整体 6 维 Cauchy(1)，不是 `none`。
- `loop_gate_translation_m`、`loop_gate_rotation_rad` 在 ICP 得到相对位姿后检查几何一致性，超过门限的候选不入图。门限收紧会减少错误边，也可能拒绝真实回环。
- `sc_loop_icp_queue_capacity` 限制待 ICP 验证候选队列容量。队列满时会丢候选；丢弃数不能单独解释 RMSE，因为运行间候选和入图边集合也会改变。
- `playback_rate`、`use_rviz` 和 `save_keyframe_scans` 影响播放负载、可视化和磁盘输出，不直接定义回环几何约束。

更多逐次参数、日志、边 CSV 和 RMSE 结果见 [`experiments/README.md`](experiments/README.md)、[实验注册表](experiments/registry.csv) 和[结果参数速查](experiments/LOOP_CLOSURE_RESULTS_README.md)。

## 工作区内容

- `src/kitti_ros2_player/`：KITTI 点云播放、真值里程计与 ROS 2 launch / RViz 配置。
- `src/kiss-icp/`：KISS-ICP 源码快照。
- `src/sc_pgo/`：Scan Context 检索与位姿图优化。
- `experiments/`：可追溯的实验参数、命令、日志、轨迹、回环边表与汇总。
- `datasets/`：本地 KITTI 数据；数据集本身不随 Git 提交。

## 编译

在工作区根目录运行：

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

运行前可查看 launch 参数，并确认本机 `datasets/` 路径与 launch 文件配置一致。
