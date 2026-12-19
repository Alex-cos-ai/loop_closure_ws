from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path
import json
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
    lines = []
    results = {}
    for threshold in ['0.15', '0.20']:
        subset = {mode: done[threshold, mode] for mode in modes if (threshold, mode) in done}
        if not subset:
            continue
        common = sorted(set.intersection(*(set(item[0]) for item in subset.values())))
        lines.append(f'sc_dist_thres={threshold} common_keyframes={len(common)} frames={common[0]}..{common[-1]}')
        lines.append('kernel pos_rmse_m rot_rmse_deg input_pos_rmse_m input_rot_rmse_deg detected accepted rejected dropped rot_downweighted trans_downweighted keyframes')
        results[threshold] = {'common_keyframes': len(common), 'runs': {}}
        for mode, (ix, errors, stats) in subset.items():
            sel = np.searchsorted(ix, common)
            opt_p, opt_r = np.sqrt(np.mean(errors['optimized'][sel]**2, axis=0))
            odom_p, odom_r = np.sqrt(np.mean(errors['odom'][sel]**2, axis=0))
            counts = [stats.get(k) for k in ('detected', 'accepted', 'rejected', 'dropped', 'rot_downweighted', 'trans_downweighted')]
            lines.append(f'{mode} {opt_p:.6f} {opt_r:.6f} {odom_p:.9f} {odom_r:.6f} ' + ' '.join(map(str, counts)) + f' {len(ix)}')
            results[threshold]['runs'][mode] = dict(opt_p=float(opt_p), opt_r=float(opt_r), odom_p=float(odom_p), odom_r=float(odom_r), keyframes=len(ix), **stats)
        lines.append('')
    summary = '\n'.join(lines) + '\n'
    (root / 'comparison.txt').write_text(summary)
    (root / 'comparison.json').write_text(json.dumps(results, indent=2) + '\n')
    print(summary, flush=True)


def replay(threshold, mode, domain):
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
        stats = {k:int(v) for k,v in re.findall(r'(\w+)=(\d+)', summary[-1])}
    entries = re.findall(r'SC loop factor at insertion: .*?kernel=(\w+) .*?rot_weight=([\d.eE+-]+) .*?trans_weight=([\d.eE+-]+)', text)
    assert all(k == mode for k, _, _ in entries)
    if not stats:
        stats = {'detected': text.count('Loop detected! '), 'accepted': len(entries),
                 'rejected': text.count('ICP fitness test failed'), 'dropped': None}
    else:
        assert len(entries) == stats['accepted'], (d, len(entries), stats)
    stats['rot_downweighted'] = sum(float(r) < 0.999999 for _, r, _ in entries)
    stats['trans_downweighted'] = sum(float(t) < 0.999999 for _, _, t in entries)
    idx, errors = read_run(d)
    for scan in (d / 'Scans').glob('*.pcd'):
        scan.unlink()
    (d / 'factor_stats.json').write_text(json.dumps(stats, indent=2) + '\n')
    print(f'{time.strftime("%T")} done {threshold} {mode} keyframes={len(idx)} {stats}', flush=True)
    return idx, errors, stats

print(f'Results: {root}', flush=True)
for threshold in ['0.15', '0.20']:
    with ThreadPoolExecutor(max_workers=3) as pool:
        futures = {pool.submit(replay, threshold, mode, 61+i): mode for i, mode in enumerate(modes)}
        for future in as_completed(futures):
            mode = futures[future]
            done[threshold, mode] = future.result()
            report()
print('BENCHMARK COMPLETE', flush=True)
