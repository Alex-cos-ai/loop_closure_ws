# KITTI 00 legacy Cauchy reproduction: comparison

All runs use KITTI odometry sequence 00, frames 0 through 4540, ground-truth poses as odometry input, `sc_dist_thres=0.15`, playback rate 1.0, and the same SC/ICP launch parameters recorded in each run's `manifest.json`. E1 and E2 were launched sequentially. The exact commands, environment, source hashes, raw logs, trajectories, keyframe timestamps, and accepted-edge CSV files are stored beside each manifest.

| Run | Loop kernel | Scheduler | Translation RMSE (m) | Rotation RMSE (deg) | Keyframes | Accepted edge rows | Unique accepted pairs | Queue drops | ICP queued / processed | Pending estimate at shutdown |
|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Historical baseline, 2026-12-17 | Legacy whole-factor Cauchy(1) | Historical | 4.257565 | 1.047141 | 4195 | Not retained | Not retained | Not retained | Not retained | Not retained |
| New implementation baseline | None | Bounded/deduplicated | 12.278775 | 3.510203 | 4195 | 92 | Not retained | 95 | 129 / 129 | 0 |
| E1: kernel only | Legacy whole-factor Cauchy(1) | Bounded/deduplicated | **3.985979** | **0.836745** | 4195 | 128 | 128 | 72 | 129 / 129 | 0 |
| E2: kernel + legacy scheduler | Legacy whole-factor Cauchy(1) | Legacy repeated 10 Hz, no queue cap | 35.173882 | 8.455024 | 4195 | 175 | 59 | 0 | 694 / 341 | **about 353** |

## Interpretation

E1 is within 0.271586 m of the historical 4.257565 m result, so it reproduces the historical translation RMSE within the requested ±0.5 m tolerance. E1 changes the factor noise construction to the old single 6D Cauchy(1) model while keeping the current scheduler. This indicates that restoring the old scheduler is not necessary to reach the historical error range in this run.

E2 did not drain its ICP candidate queue before shutdown. Its 35.173882 m RMSE is therefore an incomplete-run result and cannot establish the converged effect of the legacy scheduler. The zero queue-drop count means no candidate was rejected at enqueue time; it does not mean all candidates were processed. It also accepted 175 edge rows but only 59 unique keyframe pairs, reflecting repeated pair insertions under legacy scheduling.

The strongest supported conclusion is that the whole-factor Cauchy(1) model is sufficient to recover the historical RMSE range under the current scheduler. The independent effect of legacy scheduling remains unmeasured until a controlled run stops candidate generation after playback and waits for the ICP queue to drain before saving the final graph.

## Reproduction artifacts

- Historical summary: `../../../../results/kitti00_gt_sc_sweep_20261217_201334_wOu9do/comparison.txt` (local ignored results directory; key summary copied into `experiments/registry.csv` and this report).
- New none baseline: historical local result, recorded in `experiments/registry.csv`; its original artifacts were not retained in Git.
- E1 raw artifacts: `E1_kernel_only/`.
- E2 raw artifacts: `E2_kernel_plus_legacy_schedule/`.
- Experiment launcher/archiver: `run_reproduction.py`.
