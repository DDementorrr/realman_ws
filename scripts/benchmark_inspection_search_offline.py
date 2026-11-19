#!/usr/bin/env python3
"""Benchmark recorded visual targets against isolated MoveIt IK; no hardware.
Requires a planning-only stack in domain 87. Records per-target budgets/results.
"""
import argparse
import json
from pathlib import Path
import threading
import time
import numpy as np
import cv2
import rclpy
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from inspection_pkg.align_node import AlignNode
from inspection_pkg import targets
from inspection_pkg.inspection_safety import NAMES,turning_points
from inspection_pkg.hardware_auto_inspection_v2 import HardwareAutoInspectionV2
from rclpy.parameter import Parameter
from types import SimpleNamespace
import os

p=argparse.ArgumentParser(description=__doc__);p.add_argument('record',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
if os.environ.get('ROS_DOMAIN_ID')!='87':p.error('requires offline domain 87')
a.output.mkdir(parents=True,exist_ok=False)
d=json.loads((a.record/'001_home_start.json').read_text());image=cv2.imread(str(a.record/'001_home_start_rgb.png'))
K=np.array(d['camera_info']['k']).reshape(3,3);D=np.array(d['camera_info']['d'])
from ament_index_python.packages import get_package_share_directory
import yaml
cal=yaml.safe_load(Path(get_package_share_directory('rm_description'),'config/d455_deployed_calibration.yaml').read_text())['transforms']
T_lc=np.array(cal['mount']['matrix'])@np.array(cal['color_optical']['matrix']);T_bc=np.array(d['base_link_to_Link6_at_image'])@T_lc
rclpy.init(args=['--ros-args','-p','plan_execute:=false','-p','plan_dist_n:=6','-p','plan_solver_timeout:=0.005',
 '-p','plan_time_budget:=20.0','-p','plan_max_ik:=1500','-p','plan_refine:=false',
 '-p','ik_avoid_collisions:=true','-p','hard_joint_margin_deg:=5.0',
 '-p','ik_margin_min:=0.0','-p','plan_margin_min:=0.0',
 '-p',f'plan_report_dir:={a.output.resolve()}'])
n=AlignNode();n._js=[d['joint_positions'][name] for name in NAMES];n._js_t=time.time();n.K=K
n._active_cam_frame=d['frame'];n._active_src='recorded_home_image'
ex=MultiThreadedExecutor(num_threads=4);ex.add_node(n);t=threading.Thread(target=ex.spin,daemon=True);t.start()
rows=[]
try:
 if {'rm_driver','rm_control'} & set(n.get_node_names()):raise RuntimeError('Hardware nodes found')
 snapshot=dict(frame=d['frame'],T_base_camera=T_bc.tolist(),T_Link6_camera=T_lc.tolist(),targets={})
 for mid in (0,2,8,15):
  info=targets.detect(image,K,D,'aruco',aruco=('DICT_4X4_50',mid,.05))
  if info is not None:snapshot['targets'][str(mid)]={k:(v.tolist() if isinstance(v,np.ndarray) else v) for k,v in info.items()}
 snapshot_path=a.output/'target_snapshot.json';snapshot_path.write_text(json.dumps(snapshot))
 n.plan_snapshot_file=str(snapshot_path);n.plan_model_file=str(a.record/'robot.urdf')
 for mid in (0,2,8,15):
  if str(mid) not in snapshot['targets']:rows.append(dict(id=mid,status='not_visible'));continue
  n.aruco=(n.aruco[0],mid,n.aruco[2]);n._js_t=time.time()
  start=time.monotonic();res=n.cb_plan_best_pose(Trigger.Request(),Trigger.Response())
  row=dict(id=mid,seconds=time.monotonic()-start,solved=res.success,message=res.message,candidate_evaluations=n._plan_calls[0])
  f=a.output/f'plan_{mid}.json'
  if f.is_file():row['candidate']=json.loads(f.read_text())
  if res.success:n._js=row['candidate']['joints'];n._js_t=time.time()
  rows.append(row);print(json.dumps({k:v for k,v in row.items() if k!='candidate'},ensure_ascii=False),flush=True)
finally:
 (a.output/'summary.json').write_text(json.dumps(dict(scope='recorded Home images, offline IK, no motion',results=rows),ensure_ascii=False,indent=2))
 ex.shutdown();t.join();n.destroy_node();rclpy.shutdown()
