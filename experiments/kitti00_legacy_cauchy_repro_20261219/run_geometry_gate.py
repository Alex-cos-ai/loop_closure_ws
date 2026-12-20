#!/usr/bin/env python3
"""Run one serial KITTI 00 geometry-gate experiment and archive all outputs."""
from __future__ import annotations
import argparse,csv,hashlib,json,os,re,signal,subprocess,time
from pathlib import Path
import numpy as np
WS=Path(__file__).resolve().parents[2]
ROOT=Path(__file__).resolve().parent/'geometry_gate_20261219'
GT=WS/'datasets/KITTI/data_odometry_poses/dataset/poses/00.txt'
TIMES=WS/'datasets/KITTI/data_odometry_color/dataset/sequences/00/times.txt'
CALIB=WS/'datasets/KITTI/data_odometry_calib/dataset/sequences/00/calib.txt'
FILES=['src/sc_pgo/include/sc_pgo/loop_noise.hpp','src/sc_pgo/src/laserPosegraphOptimization.cpp','src/kitti_ros2_player/launch/kitti_scan_context_gt_demo.launch.py']
EDGE_RE=re.compile(r'SC loop factor at insertion: prev=(\d+) curr=(\d+) kernel=([^ ]+) .*?rot_rad=\[([^]]+)\] rot_norm_rad=([0-9.eE+-]+) rot_weight=([0-9.eE+-]+) .*?trans_m=\[([^]]+)\] trans_norm_m=([0-9.eE+-]+) trans_weight=([0-9.eE+-]+)')
REJECT_RE=re.compile(r'SC loop geometry gate rejected: prev=(\d+) curr=(\d+) rot_rad=\[([^]]+)\] rot_norm_rad=([0-9.eE+-]+) gate_rot_rad=([0-9.eE+-]+) trans_m=\[([^]]+)\] trans_norm_m=([0-9.eE+-]+) gate_trans_m=([0-9.eE+-]+)')
STATS_RE=re.compile(r'SC loop stats: detected=(\d+) queued=(\d+) duplicates=(\d+) dropped=(\d+) icp_processed=(\d+) accepted=(\d+) rejected=(\d+) geometry_rejected=(\d+)')
def git(*a):return subprocess.check_output(['git',*a],cwd=WS,text=True).strip()
def evaluate(d):
 st=np.loadtxt(TIMES,ndmin=1);ot=np.loadtxt(d/'times.txt',ndmin=1);a=np.rint(st*1e9).astype(np.int64);b=np.rint(ot*1e9).astype(np.int64);ix=np.searchsorted(a,b)
 if np.any(ix>=len(a)) or not np.array_equal(a[ix],b):raise RuntimeError('timestamps do not map to KITTI')
 gt=np.loadtxt(GT).reshape(-1,3,4);tl=next(x[3:] for x in CALIB.read_text().splitlines() if x.startswith('Tr:'));tr=np.eye(4);tr[:3]=np.fromstring(tl,sep=' ').reshape(3,4);truth=np.repeat(np.eye(4)[None],len(gt),axis=0);truth[:,:3,:4]=gt;truth=(truth@tr)[ix]
 out={'keyframes':len(ix)}
 for label in ['odom','optimized']:
  p=np.loadtxt(d/f'{label}_poses.txt',ndmin=2).reshape(-1,3,4);dp=np.linalg.norm(p[:,:,3]-truth[:,:3,3],axis=1);ang=np.arccos(np.clip((np.einsum('nij,nij->n',p[:,:,:3],truth[:,:3,:3])-1)/2,-1,1))*180/np.pi;out[label+'_translation_rmse_m']=float(np.sqrt(np.mean(dp**2)));out[label+'_rotation_rmse_deg']=float(np.sqrt(np.mean(ang**2)))
 return out
def parse_edges(d):
 text=(d/'launch.log').read_text(errors='replace'); inserted=[];rejected=[]
 for i,m in enumerate(EDGE_RE.finditer(text),1):
  a,b,k,rv,rn,rw,tv,tn,tw=m.groups();inserted.append({'order':i,'prev':int(a),'curr':int(b),'kernel':k,'rot_vec_rad':rv,'rot_norm_rad':float(rn),'rot_weight':float(rw),'trans_vec_m':tv,'trans_norm_m':float(tn),'trans_weight':float(tw)})
 for i,m in enumerate(REJECT_RE.finditer(text),1):
  a,b,rv,rn,rg,tv,tn,tg=m.groups();rejected.append({'order':i,'prev':int(a),'curr':int(b),'rot_vec_rad':rv,'rot_norm_rad':float(rn),'rotation_gate_rad':float(rg),'trans_vec_m':tv,'trans_norm_m':float(tn),'translation_gate_m':float(tg)})
 for name,items in [('loop_edges.csv',inserted),('geometry_rejected_edges.csv',rejected)]:
  with (d/name).open('w',newline='') as f:
   fields=list(items[0]) if items else ['order','prev','curr'];w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(items)
 return inserted,rejected
def main():
 ap=argparse.ArgumentParser();ap.add_argument('--translation',type=float,default=2.0);ap.add_argument('--rotation',type=float,default=.1);args=ap.parse_args()
 if args.translation<=0 or args.rotation<=0:ap.error('thresholds must be positive')
 name=f'gate_{str(args.translation).replace(".","p")}m_{str(args.rotation).replace(".","p")}rad';d=ROOT/name;d.mkdir(parents=True,exist_ok=False)
 env=os.environ.copy();env.update(ROS_DOMAIN_ID='61',ROS_LOCALHOST_ONLY='1',OMP_THREAD_LIMIT='4')
 cmd=['ros2','launch','kitti_ros2_player','kitti_scan_context_gt_demo.launch.py','start_index:=0','end_index:=4540','playback_rate:=1.0','use_rviz:=false','sc_dist_thres:=0.15','robust_kernel:=legacy_cauchy','legacy_cauchy_delta:=0.3','loop_gate_translation_m:='+str(args.translation),'loop_gate_rotation_rad:='+str(args.rotation),'sc_loop_legacy_schedule:=false','sc_loop_icp_queue_capacity:=8','save_keyframe_scans:=false','loop_delta_translation_m:=1.0','loop_delta_rotation_rad:=0.1',f'save_directory:={d}/']
 (d/'command.txt').write_text('ROS_DOMAIN_ID=61 ROS_LOCALHOST_ONLY=1 OMP_THREAD_LIMIT=4\n'+' '.join(cmd)+'\n')
 fp={'workspace_head':git('rev-parse','HEAD'),'source_sha256':{f:hashlib.sha256((WS/f).read_bytes()).hexdigest() for f in FILES}}
 manifest={'experiment':name,'status':'running','started_local':time.strftime('%Y-%m-%d %H:%M:%S %z'),'dataset':'KITTI odometry sequence 00; frames 0..4540; ground-truth odometry input','parameters':{'sc_dist_thres':0.15,'robust_kernel':'legacy_cauchy','legacy_cauchy_delta':0.3,'sc_loop_legacy_schedule':False,'sc_loop_icp_queue_capacity':8,'playback_rate':1.0,'use_rviz':False,'save_keyframe_scans':False,'loop_gate_translation_m':args.translation,'loop_gate_rotation_rad':args.rotation,'loop_delta_translation_m':1.0,'loop_delta_rotation_rad':0.1,'drain_after_player_seconds':20},'environment':{k:env[k] for k in ['ROS_DOMAIN_ID','ROS_LOCALHOST_ONLY','OMP_THREAD_LIMIT']},'command':cmd,'source_fingerprint':fp}
 (d/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');start=time.monotonic();finished=None
 with (d/'launch.log').open('w') as log:
  p=subprocess.Popen(cmd,cwd=WS,env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
  try:
   while True:
    if p.poll() is not None:raise RuntimeError(f'launch exited before controlled shutdown rc={p.returncode}')
    txt=(d/'launch.log').read_text(errors='replace')
    if finished is None and 'Finished KITTI sequence' in txt:finished=time.monotonic();print('playback done; 20 second ICP drain',flush=True)
    if finished is not None and time.monotonic()-finished>=20:break
    if time.monotonic()-start>1200:raise TimeoutError('KITTI playback timeout')
    time.sleep(1)
  finally:
   if p.poll() is None:
    p.send_signal(signal.SIGINT)
    try:p.wait(timeout=60)
    except subprocess.TimeoutExpired:os.killpg(p.pid,signal.SIGTERM);p.wait(timeout=15);raise
 txt=(d/'launch.log').read_text(errors='replace')
 if p.returncode!=0 or 'process has died' in txt:raise RuntimeError('abnormal launch shutdown')
 mm=list(STATS_RE.finditer(txt))
 if not mm:raise RuntimeError('missing final SC loop stats')
 keys=['detected','queued','duplicates','dropped','icp_processed','accepted','icp_rejected','geometry_rejected'];stats=dict(zip(keys,map(int,mm[-1].groups())))
 inserted,rejected=parse_edges(d);metrics=evaluate(d);pending=max(0,stats['queued']-stats['icp_processed'])
 manifest.update(status='complete' if pending==0 else 'incomplete_queue_pending',finished_local=time.strftime('%Y-%m-%d %H:%M:%S %z'),metrics=metrics,loop_statistics=stats,inserted_edge_rows=len(inserted),geometry_rejected_edge_rows=len(rejected),queue_pending_at_shutdown_estimate=pending,artifacts=['command.txt','launch.log','manifest.json','times.txt','odom_poses.txt','optimized_poses.txt','loop_edges.csv','geometry_rejected_edges.csv'])
 (d/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n');result={'experiment':name,**metrics,**stats,'inserted_edge_rows':len(inserted),'geometry_rejected_edge_rows':len(rejected),'pending':pending}
 (d/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(f"DONE {name}: trans={metrics['optimized_translation_rmse_m']:.6f}m rot={metrics['optimized_rotation_rmse_deg']:.6f}deg inserted={len(inserted)} gate_rejected={len(rejected)} ICP_rejected={stats['icp_rejected']} dropped={stats['dropped']} keyframes={metrics['keyframes']} pending={pending}",flush=True)
if __name__=='__main__':main()
