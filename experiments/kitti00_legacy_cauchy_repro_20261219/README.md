# KITTI 00 legacy Cauchy reproduction

Run from the workspace root after building and loading the ROS 2 environment:

```bash
cd ~/loop_closure_ws
source install/setup.bash
python3 experiments/kitti00_legacy_cauchy_repro_20261219/run_reproduction.py
```

The script runs E1 then E2 sequentially. E1 uses the current bounded/deduplicated scheduler; E2 reenables the legacy 10 Hz scheduling, allowing duplicate candidate enqueueing and disabling the queue limit. Both runs use the same full KITTI 00 ground-truth input, SC threshold 0.15, legacy 6D Cauchy(1), playback rate 1.0, and all other listed launch settings. Each run records its command, environment, source fingerprint, log, trajectories, keyframe timestamps, accepted edge CSV, metrics, and loop queue counters.

`save_keyframe_scans:=false` avoids writing large PCD copies and does not change factor construction. The production default remains `true`.
