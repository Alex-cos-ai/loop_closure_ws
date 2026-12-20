#!/usr/bin/env python3
"""Serial legacy whole-factor Cauchy delta sweep for KITTI 00."""
from __future__ import annotations
import csv, hashlib, json, os, re, signal, subprocess, time
from pathlib import Path
import numpy as np

WS = Path(__file__).resolve().parents[2]
ROOT = Path(__file__).resolve().parent / "delta_sweep_20261219"
GT = WS / "datasets/KITTI/data_odometry_poses/dataset/poses/00.txt"
TIMES = WS / "datasets/KITTI/data_odometry_color/dataset/sequences/00/times.txt"
CALIB = WS / "datasets/KITTI/data_odometry_calib/dataset/sequences/00/calib.txt"
DELTAS = [0.3, 0.5, 0.7, 1.0, 1.5]
EDGE_RE = re.compile(
    r"SC loop factor at insertion: prev=(\d+) curr=(\d+) kernel=([^ ]+) "
    r".*?rot_rad=\[([^]]+)\] rot_norm_rad=([0-9.eE+-]+) rot_weight=([0-9.eE+-]+) "
    r".*?trans_m=\[([^]]+)\] trans_norm_m=([0-9.eE+-]+) trans_weight=([0-9.eE+-]+)"
)
STATS_RE = re.compile(
    r"SC loop stats: detected=(\d+) queued=(\d+) duplicates=(\d+) dropped=(\d+) "
    r"icp_processed=(\d+) accepted=(\d+) rejected=(\d+)"
)
SOURCE_FILES = [
    "src/sc_pgo/include/sc_pgo/loop_noise.hpp",
    "src/sc_pgo/src/laserPosegraphOptimization.cpp",
    "src/kitti_ros2_player/launch/kitti_scan_context_gt_demo.launch.py",
]

def run(cmd, **kw):
    return subprocess.check_output(cmd, cwd=WS, text=True, **kw).strip()

def fingerprint():
    return {
        "workspace_head": run(["git", "rev-parse", "HEAD"]),
        "source_sha256": {f: hashlib.sha256((WS/f).read_bytes()).hexdigest() for f in SOURCE_FILES},
    }

def evaluate(d):
    source_t=np.loadtxt(TIMES,ndmin=1); out_t=np.loadtxt(d/"times.txt",ndmin=1)
    all_ns=np.rint(source_t*1e9).astype(np.int64); out_ns=np.rint(out_t*1e9).astype(np.int64)
    ix=np.searchsorted(all_ns,out_ns)
    if np.any(ix>=len(all_ns)) or not np.array_equal(all_ns[ix],out_ns):
        raise RuntimeError("Output timestamps do not map to KITTI frame times")
    gt=np.loadtxt(GT).reshape(-1,3,4)
    trline=next(x[3:] for x in CALIB.read_text().splitlines() if x.startswith("Tr:"))
    tr=np.eye(4); tr[:3]=np.fromstring(trline,sep=" ").reshape(3,4)
    truth=np.repeat(np.eye(4)[None],len(gt),axis=0); truth[:,:3,:4]=gt; truth=truth@tr; truth=truth[ix]
    out={"keyframes":len(ix)}
    for label in ("odom","optimized"):
        actual=np.loadtxt(d/f"{label}_poses.txt",ndmin=2).reshape(-1,3,4)
        pos=np.linalg.norm(actual[:,:,3]-truth[:,:3,3],axis=1)
        trace=np.einsum("nij,nij->n",actual[:,:,:3],truth[:,:3,:3])
        rot=np.arccos(np.clip((trace-1)/2,-1,1))*180/np.pi
        out[label+"_translation_rmse_m"]=float(np.sqrt(np.mean(pos**2)))
        out[label+"_rotation_rmse_deg"]=float(np.sqrt(np.mean(rot**2)))
    return out

def parse_log(d):
    text=(d/"launch.log").read_text(errors="replace")
    edges=[]
    for order,m in enumerate(EDGE_RE.finditer(text),1):
        prev,curr,k,rv,rn,rw,tv,tn,tw=m.groups()
        edges.append({"order":order,"prev":int(prev),"curr":int(curr),"kernel":k,
            "rot_vec_rad":rv,"rot_norm_rad":float(rn),"rot_weight":float(rw),
            "trans_vec_m":tv,"trans_norm_m":float(tn),"trans_weight":float(tw)})
    with (d/"loop_edges.csv").open("w",newline="") as f:
        w=csv.DictWriter(f,fieldnames=list(edges[0]) if edges else ["order","prev","curr"]);w.writeheader();w.writerows(edges)
    ms=list(STATS_RE.finditer(text))
    if not ms: raise RuntimeError(f"Missing loop counters in {d}/launch.log")
    names=["detected","queued","duplicates","dropped","icp_processed","accepted","rejected"]
    stats=dict(zip(names,map(int,ms[-1].groups())))
    stats.update(accepted_edge_rows=len(edges),unique_accepted_edge_pairs=len({(e['prev'],e['curr']) for e in edges}))
    return stats

def one(delta, fp):
    name=f"delta_{delta:.1f}"; d=ROOT/name
    d.mkdir(parents=True,exist_ok=False)
    env=os.environ.copy(); env.update(ROS_DOMAIN_ID="61",ROS_LOCALHOST_ONLY="1",OMP_THREAD_LIMIT="4")
    cmd=["ros2","launch","kitti_ros2_player","kitti_scan_context_gt_demo.launch.py",
         "start_index:=0","end_index:=4540","playback_rate:=1.0","use_rviz:=false",
         "sc_dist_thres:=0.15","robust_kernel:=legacy_cauchy",f"legacy_cauchy_delta:={delta:.1f}",
         "sc_loop_legacy_schedule:=false","sc_loop_icp_queue_capacity:=8","save_keyframe_scans:=false",
         "loop_delta_translation_m:=1.0","loop_delta_rotation_rad:=0.1",f"save_directory:={d}/"]
    (d/"command.txt").write_text("ROS_DOMAIN_ID=61 ROS_LOCALHOST_ONLY=1 OMP_THREAD_LIMIT=4\n"+" ".join(cmd)+"\n")
    manifest={"experiment":name,"status":"running","started_local":time.strftime("%Y-%m-%d %H:%M:%S %z"),
      "dataset":"KITTI odometry sequence 00; frames 0..4540; ground truth odometry input",
      "parameters":{"sc_dist_thres":0.15,"robust_kernel":"legacy_cauchy","legacy_cauchy_delta":delta,
        "legacy_cauchy_whitened_delta":delta,"factor":"single 6D BetweenFactor<Pose3>, diagonal variances [0.5]*6",
        "sc_loop_legacy_schedule":False,"sc_loop_icp_queue_capacity":8,"playback_rate":1.0,
        "use_rviz":False,"save_keyframe_scans":False,"loop_delta_translation_m":1.0,
        "loop_delta_rotation_rad":0.1,"drain_after_player_seconds":20},
      "environment":{k:env[k] for k in ("ROS_DOMAIN_ID","ROS_LOCALHOST_ONLY","OMP_THREAD_LIMIT")},
      "command":cmd,"source_fingerprint":fp}
    (d/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    started=time.monotonic(); done=None
    with (d/"launch.log").open("w") as log:
        p=subprocess.Popen(cmd,cwd=WS,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        deadline=started+1200
        try:
            while True:
                if p.poll() is not None: raise RuntimeError(f"{name}: exited before controlled shutdown rc={p.returncode}")
                content=(d/"launch.log").read_text(errors="replace")
                if done is None and "Finished KITTI sequence" in content:
                    done=time.monotonic(); print(f"{name}: playback done; 20 s drain",flush=True)
                if done is not None and time.monotonic()-done>=20: break
                if time.monotonic()>deadline: raise TimeoutError(f"{name}: playback timeout")
                time.sleep(1)
        finally:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:p.wait(timeout=60)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=15);raise
    text=(d/"launch.log").read_text(errors="replace")
    if p.returncode!=0 or "process has died" in text: raise RuntimeError(f"{name}: abnormal launch exit")
    metrics=evaluate(d); stats=parse_log(d)
    pending=max(0,stats["queued"]-stats["icp_processed"])
    manifest.update(status="complete" if pending==0 else "incomplete_queue_pending",
        finished_local=time.strftime("%Y-%m-%d %H:%M:%S %z"),metrics=metrics,loop_statistics=stats,
        queue_pending_at_shutdown_estimate=pending,
        artifacts=["command.txt","launch.log","manifest.json","times.txt","odom_poses.txt","optimized_poses.txt","loop_edges.csv"])
    (d/"manifest.json").write_text(json.dumps(manifest,indent=2)+"\n")
    result={"experiment":name,**metrics,**stats,"pending":pending}
    print(f"DONE {name}: translation={metrics['optimized_translation_rmse_m']:.6f} m rotation={metrics['optimized_rotation_rmse_deg']:.6f} deg accepted={stats['accepted']} dropped={stats['dropped']} keyframes={metrics['keyframes']} pending={pending}",flush=True)
    return result

def main():
    ROOT.mkdir(parents=True,exist_ok=False)
    fp=fingerprint(); results=[]
    for delta in DELTAS: results.append(one(delta,fp))
    (ROOT/"summary.json").write_text(json.dumps({"source_fingerprint":fp,"runs":results},indent=2)+"\n")
    print(f"SUMMARY: {ROOT/'summary.json'}",flush=True)
if __name__=="__main__":main()
