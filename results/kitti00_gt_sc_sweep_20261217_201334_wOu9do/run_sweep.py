from pathlib import Path
import hashlib
import os
import re
import shutil
import signal
import subprocess
import time
import numpy as np

out = Path(os.environ['SWEEP_DIR']).resolve()
workspace = Path.cwd()
seq = workspace / 'datasets/KITTI'
source_stamps = np.loadtxt(seq / 'data_odometry_color/dataset/sequences/00/times.txt')
def ns(t):
    return np.rint(np.asarray(t) * 1e9).astype(np.int64)
source_ns = ns(source_stamps)
poses = np.loadtxt(seq / 'data_odometry_poses/dataset/poses/00.txt').reshape(-1, 3, 4)
calib = (seq / 'data_odometry_calib/dataset/sequences/00/calib.txt').read_text()
tr = np.eye(4)
tr[:3] = np.fromstring(next(s[3:] for s in calib.splitlines() if s.startswith('Tr:')), sep=' ').reshape(3,4)
truth = poses @ tr


def evaluate(directory):
    t = np.loadtxt(directory / 'times.txt', ndmin=1)
    stamps = ns(t)
    index = np.searchsorted(source_ns, stamps)
    if np.any(index >= len(source_ns)) or not np.array_equal(source_ns[index], stamps):
        raise ValueError(f'{directory}: times not exact KITTI stamps')
    if index[-1] != len(source_ns) - 1 or np.any(np.diff(index) <= 0):
        raise ValueError(f'{directory}: incomplete/nonmonotone keyframe trajectory')
    errors = {}
    for kind in ('odom', 'optimized'):
        actual = np.loadtxt(directory / f'{kind}_poses.txt', ndmin=2).reshape(-1, 3, 4)
        if len(index) != len(actual) or not np.all(np.isfinite(actual)):
            raise ValueError(f'{directory}: invalid trajectory length/values')
        gt = truth[index]
        pos = np.linalg.norm(actual[:, :, 3] - gt[:, :, 3], axis=1)
        angle = np.arccos(np.clip((np.einsum('nij,nij->n', actual[:, :, :3], gt[:, :, :3]) - 1) / 2, -1, 1)) * 180 / np.pi
        errors[kind] = np.array([pos, angle])
    return index, errors


def rmse(x):
    return np.sqrt(np.mean(x*x,axis=1))

runs = {
    '0.20': workspace / 'results/kitti00_gt_isolation_paired',
    '0.15': workspace / 'results/kitti00_gt_sc015_20261217_194147',
}
stats = {}


def report():
    evaluated = {k: evaluate(d) for k,d in runs.items()}
    common = sorted(set.intersection(*(set(value[0]) for value in evaluated.values())))
    lines = [f'common_keyframes={len(common)} KITTI frames={common[0]}..{common[-1]}',
             'threshold total_keyframes position_RMSE_m rotation_RMSE_deg gt_input_pos_RMSE_m gt_input_rot_RMSE_deg optimized_final_translation_m']
    for k, (ix, errors) in evaluated.items():
        sel = np.searchsorted(ix, common)
        pos, rot = rmse(errors['optimized'][:,sel]); base_p,base_r = rmse(errors['odom'][:,sel])
        lines.append(f'{k} {len(ix)} {pos:.9f} {rot:.9f} {base_p:.9f} {base_r:.9f} {errors["optimized"][0,-1]:.9f}')
        if k in stats:
            lines.append(f'  {stats[k]}')
    text = '\n'.join(lines) + '\n'
    (out / 'comparison.txt').write_text(text)
    print(text, end='', flush=True)


def signature(d):
    names = ['times.txt', 'odom_poses.txt', 'optimized_poses.txt']
    return tuple((p.stat().st_size,p.stat().st_mtime_ns) if p.is_file() else None for p in (d / name for name in names))


def replay(threshold):
    d = out / ('sc' + threshold.replace('.', ''))
    d.mkdir(exist_ok=False)
    logfile = d / 'launch.log'
    args = ['ros2','launch','kitti_ros2_player','kitti_scan_context_gt_demo.launch.py',
            'start_index:=0','end_index:=4540','playback_rate:=1.0','use_rviz:=false',
            f'sc_dist_thres:={threshold}', f'save_directory:={d}/']
    (d / 'command.txt').write_text(' '.join(args) + '\n')
    print(f'{time.strftime("%T")} starting threshold {threshold}: {logfile}', flush=True)
    with logfile.open('wb') as log:
        proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                start_new_session=True)
        try:
            deadline = time.monotonic() + 720
            finished = None
            prev = signature(d)
            last_change = time.monotonic()
            while True:
                if proc.poll() is not None:
                    raise RuntimeError(f'launch exited early: {proc.returncode}')
                now = time.monotonic()
                sig = signature(d)
                if prev != sig:
                    last_change, prev = now, sig
                if finished is None and 'Finished KITTI sequence' in logfile.read_text(errors='replace'):
                    finished = now
                    print(f'{time.strftime("%T")} threshold {threshold}: player finished; waiting for PGO writes to settle', flush=True)
                if finished is not None and now - max(finished, last_change) >= 20:
                    break
                if now > deadline:
                    raise TimeoutError(f'{threshold}: replay or settling timed out')
                time.sleep(2)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=40)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGTERM)
                    proc.wait(timeout=15)
                    raise RuntimeError(f'{threshold}: shutdown exceeded timeout')
    text = logfile.read_text(errors='replace')
    if proc.returncode != 0 or 'process has died' in text:
        raise RuntimeError(f'{threshold}: abnormal launch shutdown, inspect {logfile}')
    match = re.findall(r'SC loop stats: [^\r\n]+', text)
    if not match:
        processed = text.count('ICP fitness test passed') + text.count('ICP fitness test failed')
        stats[threshold] = (f'no shutdown stats; stdout: detected={text.count("Loop detected! ")} '
                            f'accepted={text.count("ICP fitness test passed")} rejected={text.count("ICP fitness test failed")} '
                            f'ICP_fitness_outcomes={processed}; queue_overflow_log_lines={text.count("Dropping SC loop candidate")}')
    else:
        stats[threshold] = match[-1]
    evaluate(d)  # check outputs before removing expendable, generated scan copies
    scans = d / 'Scans'
    if scans.is_dir():
        shutil.rmtree(scans)
    runs[threshold] = d
    print(f'{time.strftime("%T")} threshold {threshold}: done; {stats[threshold]}', flush=True)
    report()

print(out, flush=True)
for p in ('install/sc_pgo/lib/sc_pgo/alaserPGO','install/kitti_ros2_player/share/kitti_ros2_player/launch/kitti_scan_context_gt_demo.launch.py'):
    item = Path(p)
    print(f'{hashlib.sha256(item.read_bytes()).hexdigest()} {item.resolve()}', flush=True)
report()
for threshold in ('0.12','0.10'):
    replay(threshold)
print('SWEEP COMPLETE', flush=True)
