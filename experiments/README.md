# Experiment records

This directory contains Git-tracked experiment definitions and compact outputs. Large source datasets stay in the local `datasets/` directory and are referenced by path and dataset identity in each manifest.

For every run, preserve at least:

- exact launch command and environment overrides;
- dataset/sequence and timestamp/ground-truth/calibration paths;
- source revision plus hashes of the actual source files used;
- all SC, kernel, scheduling, playback, queue, and output parameters;
- raw launch log, optimized and odometry trajectories, keyframe timestamps, accepted loop-edge CSV;
- RMSE and detected/queued/processed/accepted/rejected/dropped counts.

`registry.csv` is the index across historical and future experiments. Add one row per run; never replace a previous run when a parameter changes. Run directories include a `manifest.json` so a row can be traced to the full command and artifacts.
