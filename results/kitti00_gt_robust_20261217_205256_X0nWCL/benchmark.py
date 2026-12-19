from pathlib import Path
import json
import hashlib
import csv
from datetime import datetime, timezone
import os
import re
import signal
import subprocess
import time
import numpy as np

workspace = Path.cwd()
root = Path(os.environ['ROBUST_RESULTS']).resolve()
kit = workspace / 'datasets/KITTI'
kit_times = np.loadtxt(kit / 'data_odometry_color/dataset/sequences/00/times.txt')
kit_ns = np.rint(kit_times * 1e9).astype(np.int64)
tr = np.eye(4)
calib = (kit / 'data_odometry_calib/dataset/sequences/00/calib.txt').read_text()
tr[:3] = np.fromstring(next(s[3:] for s in calib.splitlines() if s.startswith('Tr:')), sep=' ').reshape(3, 4)
gt = np.loadtxt(kit / 'data_odometry_poses/dataset/poses/00.txt').reshape(-1, 3, 4) @ tr
modes = ['none', 'huber', 'cauchy']
done = {}


def read_run(d):
    run_ns = np.rint(np.loadtxt(d / 'times.txt', ndmin=1) * 1e9).astype(np.int64)
    index = np.searchsorted(kit_ns, run_ns)
    if (np.any(index >= len(kit_ns)) or not np.array_equal(kit_ns[index], run_ns)
            or np.any(np.diff(index) <= 0) or index[-1] != len(kit_ns) - 1):
        raise ValueError(f'{d}: invalid keyframe timestamps or did not reach last frame')
    err = {}
    for name in ['odom', 'optimized']:
        p = np.loadtxt(d / (name + '_poses.txt')).reshape(-1, 3, 4)
        if len(p) != len(index) or not np.all(np.isfinite(p)):
            raise ValueError(f'{d}: invalid {name} poses')
        g = gt[index]
        trans = np.linalg.norm(p[:, :, 3] - g[:, :, 3], axis=1)
        rot = np.degrees(np.arccos(np.clip((np.einsum('nij,nij->n', p[:, :, :3], g[:, :, :3])-1)*0.5, -1, 1)))
        err[name] = np.column_stack((trans, rot))
    return index, err


def report():
    lines = [
        "KITTI 00 ground-truth odometry; sequential robust-kernel benchmark",
        "threshold kernel pos_RMSE_m rot_RMSE_deg common_pos_RMSE_m common_rot_RMSE_deg accepted_edges queue_drops keyframes edge_sha256 edge_set_consistent keyframes_consistent",
    ]
    results = {}
    for threshold in ['0.15', '0.20']:
        subset = {mode: done[threshold, mode] for mode in modes if (threshold, mode) in done}
        if not subset:
            continue
        edge_sets = {mode: item[2]['edge_ids'] for mode, item in subset.items()}
        keyframe_sets = {mode: item[2]['keyframe_ids'] for mode, item in subset.items()}
        edge_consistent = len({frozenset(tuple(edge) for edge in v) for v in edge_sets.values()}) == 1 if len(subset) == len(modes) else None
        keyframes_consistent = len({tuple(v) for v in keyframe_sets.values()}) == 1 if len(subset) == len(modes) else None
        all_ix = sorted(set.intersection(*(set(item[0]) for item in subset.values())))
        results[threshold] = {'common_keyframes': len(all_ix), 'edge_set_consistent': edge_consistent,
                              'keyframes_consistent': keyframes_consistent, 'runs': {}}
        for mode in modes:
            if mode not in subset:
                continue
            ix, errors, stats = subset[mode]
            # Report each run on its own keyframes; also report common-frame RMSE
            # where all three runs have completed, to prevent coverage differences hiding in RMSE.
            pos, rot = np.sqrt(np.mean(errors['optimized'] ** 2, axis=0))
            common_sel = np.searchsorted(ix, all_ix)
            common_pos, common_rot = np.sqrt(np.mean(errors['optimized'][common_sel] ** 2, axis=0))
            edge_hash = hashlib.sha256(json.dumps(sorted(map(tuple, stats['edge_ids'])), separators=(',', ':')).encode()).hexdigest()[:16]
            consistency = 'pending' if edge_consistent is None else ('same' if edge_consistent else 'DIFFERENT')
            kf_consistency = 'pending' if keyframes_consistent is None else ('same' if keyframes_consistent else 'DIFFERENT')
            lines.append(f"{threshold} {mode} {pos:.6f} {rot:.6f} {common_pos:.6f} {common_rot:.6f} {stats['accepted']} {stats['queue_drops']} {len(ix)} {edge_hash} {consistency} {kf_consistency}")
            results[threshold]['runs'][mode] = {k: v for k, v in stats.items() if k != 'edge_ids'}
            results[threshold]['runs'][mode].update(pos_rmse_m=float(pos), rot_rmse_deg=float(rot),
                common_pos_rmse_m=float(common_pos), common_rot_rmse_deg=float(common_rot),
                keyframes=len(ix), edge_sha256=edge_hash)
        if len(subset) == len(modes):
            lines.append(f"{threshold} edge_set_check={'IDENTICAL' if edge_consistent else 'DIFFERENT'}; keyframe_id_check={'IDENTICAL' if keyframes_consistent else 'DIFFERENT'}; common_keyframes={len(all_ix)}")
        lines.append('')
    completed = sorted(
        ((datetime.fromisoformat(item[2]['started_at']), datetime.fromisoformat(item[2]['finished_at']),
          threshold, mode) for (threshold, mode), item in done.items()), key=lambda row: row[0])
    overlap = any(completed[i][1] > completed[i + 1][0] for i in range(len(completed) - 1))
    lines.append(f"execution_order_check={'OVERLAP' if overlap else 'PASS'}; runs={len(completed)}")
    with (root / 'timeline.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['order', 'threshold', 'kernel', 'started_at_utc', 'finished_at_utc'])
        for order, (started, finished, threshold, mode) in enumerate(completed, 1):
            writer.writerow([order, threshold, mode, started.isoformat(), finished.isoformat()])
    summary = '\n'.join(lines) + '\n'
    (root / 'comparison.txt').write_text(summary)
    (root / 'comparison.json').write_text(json.dumps(results, indent=2) + '\n')
    print(summary, flush=True)

def replay(threshold, mode, domain):
    global run_started
    run_started = datetime.now(timezone.utc).isoformat()
    d = root / f'sc{threshold.replace(".", "")}_{mode}'
    d.mkdir(exist_ok=False)
    log_file = d / 'launch.log'
    args = ['ros2','launch','kitti_ros2_player','kitti_scan_context_gt_demo.launch.py',
            'start_index:=0','end_index:=4540','playback_rate:=1.0','use_rviz:=false',
            f'sc_dist_thres:={threshold}', f'robust_kernel:={mode}',
            'loop_delta_translation_m:=1.0', 'loop_delta_rotation_rad:=0.1',
            f'save_directory:={d}/']
    env = {**os.environ, 'ROS_DOMAIN_ID': str(domain), 'ROS_LOCALHOST_ONLY': '1',
           'PYTHONUNBUFFERED': '1', 'RCUTILS_LOGGING_BUFFERED_STREAM': '0', 'OMP_THREAD_LIMIT': '4'}
    (d / 'command.txt').write_text(f'ROS_DOMAIN_ID={domain} ROS_LOCALHOST_ONLY=1 OMP_THREAD_LIMIT=4 ' + ' '.join(args) + '\n')
    print(f'{time.strftime("%T")} starting {threshold} {mode} domain={domain}', flush=True)
    with log_file.open('wb') as log:
        proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                env=env, start_new_session=True)
        finish = None
        previous = ()
        now = time.monotonic()
        deadline = now + 900
        last_change = now
        pruned = 0
        try:
            while True:
                if proc.poll() is not None:
                    raise RuntimeError(f'launch exited early ({proc.returncode}); {log_file}')
                now = time.monotonic()
                files = [d / f for f in ('times.txt', 'odom_poses.txt', 'optimized_poses.txt')]
                signature = tuple(f.stat().st_mtime_ns if f.exists() else 0 for f in files)
                if previous != signature:
                    previous, last_change = signature, now
                if files[0].exists():
                    # C++ appends the timestamp after savePCDFileBinary returns.
                    # Only remove own scan copies whose writes have already finished.
                    count = files[0].read_bytes().count(b'\n')
                    for index in range(pruned, max(pruned, count - 1)):
                        (d / 'Scans' / f'{index:06d}.pcd').unlink(missing_ok=True)
                    pruned = max(pruned, count - 1)
                if finish is None:
                    chunk = log_file.read_text(errors='replace')
                    if 'process has died' in chunk:
                        raise RuntimeError(f'node failed; {log_file}')
                    if 'Finished KITTI sequence' in chunk:
                        finish = now
                        print(f'{time.strftime("%T")} player finished {threshold} {mode}', flush=True)
                if finish is not None and now - max(finish, last_change) >= 20:
                    break
                if now > deadline:
                    raise TimeoutError(f'{threshold} {mode}: replay or settling timed out')
                time.sleep(2)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=60)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=20)
                    raise
    text = log_file.read_text(errors='replace')
    if proc.returncode != 0 or 'process has died' in text:
        raise RuntimeError(f'abnormal shutdown ({proc.returncode}); {log_file}')
    if f'SC loop noise: kernel={mode} delta_translation_m=1 delta_rotation_rad=0.1' not in text:
        raise ValueError(f'{d}: startup config mismatch')
    stats = {}
    summary = re.findall(r'SC loop stats: ([^\r\n]+)', text)
    if summary:
        stats = {k: int(v) for k, v in re.findall(r'(\w+)=(\d+)', summary[-1])}
    summary_accepted = stats.get('accepted')
    # The queue warning is counted directly from the launch log, independently
    # of the aggregate summary, so drops cannot be silently hidden.
    stats['queue_drops'] = len(re.findall(r'Dropping SC loop candidate because ICP queue is full', text))
    factor_re = re.compile(
        r'SC loop factor at insertion: prev=(\d+) curr=(\d+) kernel=(\w+) '
        r'rot_rad=\[([^]]+)\] rot_norm_rad=([\d.eE+-]+) rot_weight=([\d.eE+-]+) '
        r'trans_m=\[([^]]+)\] trans_norm_m=([\d.eE+-]+) trans_weight=([\d.eE+-]+)')
    factors = []
    for m in factor_re.finditer(text):
        prev, curr, kernel, rot_vec, rot_norm, rot_weight, trans_vec, trans_norm, trans_weight = m.groups()
        if kernel != mode:
            raise ValueError(f'{d}: logged kernel {kernel} != requested {mode}')
        factors.append({'prev': int(prev), 'curr': int(curr), 'kernel': kernel,
                        'rot_rad': [float(x) for x in rot_vec.split(',')],
                        'rot_norm_rad': float(rot_norm), 'rot_weight': float(rot_weight),
                        'trans_m': [float(x) for x in trans_vec.split(',')],
                        'trans_norm_m': float(trans_norm), 'trans_weight': float(trans_weight)})
    stats['accepted'] = len(factors)
    stats['edge_ids'] = [[f['prev'], f['curr']] for f in factors]
    with (d / 'loop_edges.csv').open('w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=['prev', 'curr', 'kernel', 'rot_norm_rad', 'rot_weight', 'trans_norm_m', 'trans_weight'])
        writer.writeheader()
        for edge in factors:
            writer.writerow({k: edge[k] for k in writer.fieldnames})
    if summary_accepted is not None and summary_accepted != len(factors):
        raise ValueError(f'{d}: factor log count {len(factors)} != summary accepted {summary_accepted}')
    stats['rot_downweighted'] = sum(f['rot_weight'] < 0.999999 for f in factors)
    stats['trans_downweighted'] = sum(f['trans_weight'] < 0.999999 for f in factors)
    stats['detected'] = stats.get('detected', text.count('Loop detected! '))
    stats['rejected'] = stats.get('rejected', text.count('ICP fitness test failed'))
    stats['dropped'] = stats.get('dropped', stats['queue_drops'])
    stats['started_at'] = run_started
    stats['finished_at'] = datetime.now(timezone.utc).isoformat()
    idx, errors = read_run(d)
    for scan in (d / 'Scans').glob('*.pcd'):
        scan.unlink()
    stats['keyframe_ids'] = idx.tolist()
    (d / 'factor_stats.json').write_text(json.dumps(stats, indent=2) + '\n')
    print(f"{time.strftime('%T')} done {threshold} {mode} keyframes={len(idx)} accepted={stats['accepted']} queue_drops={stats['queue_drops']}", flush=True)
    return idx, errors, stats

def load_completed(threshold, mode):
    d = root / f'sc{threshold.replace(".", "")}_{mode}'
    stats_file = d / 'factor_stats.json'
    if not stats_file.is_file() or not all((d / name).is_file() for name in
                                           ('times.txt', 'odom_poses.txt', 'optimized_poses.txt')):
        return None
    stats = json.loads(stats_file.read_text())
    if not all(k in stats for k in ('edge_ids', 'keyframe_ids', 'queue_drops', 'accepted')):
        return None
    ix, errors = read_run(d)
    return ix, errors, stats


print(f'Results: {root}', flush=True)
domain = 61
for threshold in ['0.15', '0.20']:
    for mode in modes:
        prior = load_completed(threshold, mode)
        if prior is not None:
            done[threshold, mode] = prior
            print(f'{time.strftime("%T")} reusing completed {threshold} {mode}', flush=True)
        else:
            done[threshold, mode] = replay(threshold, mode, domain)
        domain += 1
        report()
print('BENCHMARK COMPLETE', flush=True)
