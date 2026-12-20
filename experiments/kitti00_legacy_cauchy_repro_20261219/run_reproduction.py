#!/usr/bin/env python3
"""Serial E1/E2 reproduction of the historical KITTI 00 SC-PGO setup."""
from __future__ import annotations

import csv
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

import numpy as np

WS = Path(__file__).resolve().parents[2]
ROOT = Path(__file__).resolve().parent
GT = WS / "datasets/KITTI/data_odometry_poses/dataset/poses/00.txt"
TIMES = WS / "datasets/KITTI/data_odometry_color/dataset/sequences/00/times.txt"
CALIB = WS / "datasets/KITTI/data_odometry_calib/dataset/sequences/00/calib.txt"
SC_SOURCE_FILES = [
    "src/laserPosegraphOptimization.cpp",
    "include/sc_pgo/loop_noise.hpp",
]
ROOT_SOURCE_FILES = [
    "src/kitti_ros2_player/launch/kitti_scan_context_demo.launch.py",
    "src/kitti_ros2_player/launch/kitti_scan_context_gt_demo.launch.py",
]
RUNS = [
    ("E1_kernel_only", False),
    ("E2_kernel_plus_legacy_schedule", True),
]

EDGE_RE = re.compile(
    r"SC loop factor at insertion: prev=(\d+) curr=(\d+) kernel=([^ ]+) "
    r".*?rot_norm_rad=([0-9.eE+-]+) rot_weight=([0-9.eE+-]+) "
    r".*?trans_norm_m=([0-9.eE+-]+) trans_weight=([0-9.eE+-]+)"
)
STATS_RE = re.compile(
    r"SC loop stats: detected=(\d+) queued=(\d+) duplicates=(\d+) dropped=(\d+) "
    r"icp_processed=(\d+) accepted=(\d+) rejected=(\d+)"
)


def git(*args: str, cwd: Path = WS) -> str:
    return subprocess.check_output(["git", *args], cwd=cwd, text=True).strip()


def source_fingerprint() -> dict:
    files = {}
    for rel in SC_SOURCE_FILES:
        p = WS / "src/sc_pgo" / rel
        files[f"src/sc_pgo/{rel}"] = hashlib.sha256(p.read_bytes()).hexdigest()
    for rel in ROOT_SOURCE_FILES:
        p = WS / rel
        files[rel] = hashlib.sha256(p.read_bytes()).hexdigest()
    return {
        "workspace_head": git("rev-parse", "HEAD"),
        "workspace_status": git("status", "--short"),
        "sc_pgo_head": git("rev-parse", "HEAD", cwd=WS / "src/sc_pgo"),
        "source_sha256": files,
    }


def evaluate(run_dir: Path) -> dict:
    source_times = np.loadtxt(TIMES, ndmin=1)
    stamps = np.rint(source_times * 1e9).astype(np.int64)
    run_times = np.loadtxt(run_dir / "times.txt", ndmin=1)
    run_stamps = np.rint(run_times * 1e9).astype(np.int64)
    indexes = np.searchsorted(stamps, run_stamps)
    if np.any(indexes >= len(stamps)) or not np.array_equal(stamps[indexes], run_stamps):
        raise RuntimeError("PGO output times do not map exactly to KITTI 00 timestamps")
    if indexes[-1] != len(stamps) - 1 or np.any(np.diff(indexes) <= 0):
        raise RuntimeError("PGO output trajectory is incomplete or nonmonotonic")

    poses = np.loadtxt(GT).reshape(-1, 3, 4)
    tr_line = next(line[3:] for line in CALIB.read_text().splitlines() if line.startswith("Tr:"))
    tr = np.eye(4)
    tr[:3] = np.fromstring(tr_line, sep=" ").reshape(3, 4)
    truth = np.repeat(np.eye(4)[None, :, :], len(poses), axis=0)
    truth[:, :3, :4] = poses
    truth = truth @ tr
    truth = truth[indexes]

    metrics = {"keyframes": int(len(indexes))}
    for label in ("odom", "optimized"):
        actual = np.loadtxt(run_dir / f"{label}_poses.txt", ndmin=2).reshape(-1, 3, 4)
        if len(actual) != len(indexes) or not np.isfinite(actual).all():
            raise RuntimeError(f"Invalid {label} trajectory length or values")
        translation = np.linalg.norm(actual[:, :, 3] - truth[:, :3, 3], axis=1)
        trace = np.einsum("nij,nij->n", actual[:, :, :3], truth[:, :3, :3])
        rotation = np.arccos(np.clip((trace - 1.0) / 2.0, -1.0, 1.0)) * 180.0 / np.pi
        metrics[f"{label}_translation_rmse_m"] = float(np.sqrt(np.mean(translation**2)))
        metrics[f"{label}_rotation_rmse_deg"] = float(np.sqrt(np.mean(rotation**2)))
    return metrics


def parse_log(run_dir: Path) -> dict:
    text = (run_dir / "launch.log").read_text(errors="replace")
    edges = []
    for match in EDGE_RE.finditer(text):
        prev, curr, kernel, rot, rw, trans, tw = match.groups()
        edges.append({
            "prev": int(prev), "curr": int(curr), "kernel": kernel,
            "rot_norm_rad": float(rot), "rot_weight": float(rw),
            "trans_norm_m": float(trans), "trans_weight": float(tw),
        })
    edge_path = run_dir / "loop_edges.csv"
    with edge_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=[
            "prev", "curr", "kernel", "rot_norm_rad", "rot_weight", "trans_norm_m", "trans_weight",
        ])
        writer.writeheader()
        writer.writerows(edges)
    stats_matches = list(STATS_RE.finditer(text))
    if not stats_matches:
        raise RuntimeError(f"Shutdown SC loop counters missing from {run_dir / 'launch.log'}")
    fields = ["detected", "queued", "duplicates", "dropped", "icp_processed", "accepted", "rejected"]
    stats = dict(zip(fields, map(int, stats_matches[-1].groups())))
    stats["accepted_edge_rows"] = len(edges)
    stats["unique_accepted_edge_pairs"] = len({(edge["prev"], edge["curr"]) for edge in edges})
    stats["queue_drop_warning_lines"] = len(re.findall(r"Dropping SC loop candidate", text))
    return stats


def run_one(name: str, legacy_schedule: bool, fingerprint: dict) -> dict:
    run_dir = ROOT / name
    run_dir.mkdir(parents=True, exist_ok=False)
    save_dir = run_dir.resolve()
    args = [
        "ros2", "launch", "kitti_ros2_player", "kitti_scan_context_gt_demo.launch.py",
        "start_index:=0", "end_index:=4540", "playback_rate:=1.0", "use_rviz:=false",
        "sc_dist_thres:=0.15", "robust_kernel:=legacy_cauchy",
        f"sc_loop_legacy_schedule:={str(legacy_schedule).lower()}",
        "sc_loop_icp_queue_capacity:=8", "save_keyframe_scans:=false",
        "loop_delta_translation_m:=1.0", "loop_delta_rotation_rad:=0.1",
        f"save_directory:={save_dir}/",
    ]
    env = os.environ.copy()
    env.update({"ROS_DOMAIN_ID": "61", "ROS_LOCALHOST_ONLY": "1", "OMP_THREAD_LIMIT": "4"})
    (run_dir / "command.txt").write_text(
        " ".join(f"{k}={v}" for k, v in sorted({
            "ROS_DOMAIN_ID": env["ROS_DOMAIN_ID"], "ROS_LOCALHOST_ONLY": env["ROS_LOCALHOST_ONLY"],
            "OMP_THREAD_LIMIT": env["OMP_THREAD_LIMIT"],
        }.items())) + "\n" + " ".join(args) + "\n"
    )
    manifest = {
        "experiment": name,
        "status": "running",
        "started_local": time.strftime("%Y-%m-%d %H:%M:%S %z"),
        "dataset": {
            "name": "KITTI odometry sequence 00",
            "local_path": str(WS / "datasets/KITTI"),
            "frames": "0..4540 inclusive",
            "lidar": "data_odometry_velodyne/dataset/sequences/00/velodyne/*.bin",
            "timestamps": str(TIMES),
            "ground_truth": str(GT),
            "calibration": str(CALIB),
        },
        "parameters": {
            "sc_dist_thres": 0.15,
            "robust_kernel": "legacy_cauchy",
            "legacy_cauchy_definition": "single 6D BetweenFactor<Pose3>; Cauchy(1); diagonal variances [0.5]*6",
            "sc_loop_legacy_schedule": legacy_schedule,
            "sc_loop_icp_queue_capacity_parameter": 8,
            "effective_queue_limit": None if legacy_schedule else 8,
            "playback_rate": 1.0,
            "use_rviz": False,
            "save_keyframe_scans": False,
            "loop_delta_translation_m": 1.0,
            "loop_delta_rotation_rad": 0.1,
            "keyframe_meter_gap": 0.5,
            "sc_max_radius": 80.0,
            "mapviz_filter_size": 0.2,
        },
        "environment": {key: env[key] for key in ("ROS_DOMAIN_ID", "ROS_LOCALHOST_ONLY", "OMP_THREAD_LIMIT")},
        "command": args,
        "output_directory": str(run_dir),
        "source_fingerprint": fingerprint,
    }
    (run_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")

    logfile = run_dir / "launch.log"
    print(f"[{time.strftime('%F %T')}] START {name}", flush=True)
    with logfile.open("wb") as log:
        proc = subprocess.Popen(
            args, cwd=WS, env=env, stdout=log, stderr=subprocess.STDOUT,
            stdin=subprocess.DEVNULL, start_new_session=True,
        )
        finished_at = None
        deadline = time.monotonic() + 1200
        try:
            while True:
                if proc.poll() is not None:
                    raise RuntimeError(f"launch exited before controlled shutdown ({proc.returncode})")
                now = time.monotonic()
                try:
                    content = logfile.read_text(errors="replace")
                except OSError:
                    content = ""
                if finished_at is None and "Finished KITTI sequence" in content:
                    finished_at = now
                    print(f"[{time.strftime('%F %T')}] {name}: player completed; retaining 20 s drain window", flush=True)
                if finished_at is not None and now - finished_at >= 20:
                    break
                if now > deadline:
                    raise TimeoutError(f"{name}: KITTI playback exceeded 20 minute timeout")
                time.sleep(1.0)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=60)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=15)
                    raise RuntimeError(f"{name}: ROS launch did not shut down cleanly")

    text = logfile.read_text(errors="replace")
    if proc.returncode != 0 or "process has died" in text:
        raise RuntimeError(f"{name}: abnormal shutdown, inspect {logfile}")
    metrics = evaluate(run_dir)
    stats = parse_log(run_dir)
    manifest.update({
        "status": "complete",
        "finished_local": time.strftime("%Y-%m-%d %H:%M:%S %z"),
        "metrics": metrics,
        "loop_statistics": stats,
        "queue_pending_at_shutdown_estimate": max(0, stats["queued"] - stats["icp_processed"]),
        "artifacts": [
            "command.txt", "launch.log", "manifest.json", "times.txt", "odom_poses.txt",
            "optimized_poses.txt", "loop_edges.csv",
        ],
    })
    (run_dir / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(
        f"[{time.strftime('%F %T')}] DONE {name}: pos={metrics['optimized_translation_rmse_m']:.6f} m, "
        f"rot={metrics['optimized_rotation_rmse_deg']:.6f} deg, accepted={stats['accepted']}, "
        f"processed={stats['icp_processed']}, queued={stats['queued']}, dropped={stats['dropped']}, "
        f"keyframes={metrics['keyframes']}", flush=True,
    )
    return {"experiment": name, "manifest": str(run_dir / "manifest.json"), **metrics, **stats}


def main() -> None:
    fingerprint = source_fingerprint()
    all_results = []
    for name, legacy_schedule in RUNS:
        all_results.append(run_one(name, legacy_schedule, fingerprint))
    (ROOT / "reproduction_summary.json").write_text(json.dumps({
        "created_local": time.strftime("%Y-%m-%d %H:%M:%S %z"),
        "source_fingerprint": fingerprint,
        "runs": all_results,
        "historical_comparison": {
            "legacy_sc015_translation_rmse_m": 4.257565017,
            "new_sc015_none_translation_rmse_m": 12.278775,
            "target_tolerance_m": 0.5,
        },
    }, indent=2) + "\n")
    print(f"Serial reproduction finished. Summary: {ROOT / 'reproduction_summary.json'}", flush=True)


if __name__ == "__main__":
    main()
