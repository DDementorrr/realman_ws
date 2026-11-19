#!/usr/bin/env python3
"""Read-only service integration test: full-pose/limit/collision checks, invalid frame and unknown fallback."""
import json
import sys
from pathlib import Path
import numpy as np
import yaml
import rclpy
from moveit_msgs.srv import GetPositionIK
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from benchmark_inspection_map_moveit import state, pose_msg
sys.path.insert(0,str(ROOT/'scripts/reachability'))
from model import RM65Model
from run import load_config


def main():
    model=RM65Model(load_config(ROOT/'scripts/reachability/config/offline.json'))
    points=yaml.safe_load((ROOT/'reaman-inspection/ros2_ws/src/inspection_pkg/config/waypoints.yaml').read_text())
    rclpy.init();node=rclpy.create_node('verify_readonly_prior')
    cli=node.create_client(GetPositionIK,'/reachability/compute_ik')
    if not cli.wait_for_service(timeout_sec=15):raise RuntimeError('Prior service unavailable')
    cases=[]
    for p in points['waypoints']:
        cases.append((p['name'],model.fk(p['joints']),points['home'],'base_link',True))
    rng=np.random.default_rng(59065)
    for i in range(12):
        while True:
            q=rng.uniform(*model.limits.T)
            if model.valid(q):break
        cases.append((f'fresh_fk_{i}',model.fk(q),rng.uniform(*model.limits.T),'base_link',None))
    outside=np.eye(4);outside[0,3]=2.
    cases.append(('outside',outside,points['home'],'base_link',False))
    cases.append(('wrong_frame',model.fk(points['home']),points['home'],'camera_link',False))
    rows=[]
    try:
        for label,t,seed,frame,expected in cases:
            req=GetPositionIK.Request();ik=req.ik_request
            ik.group_name='rm65_arm';ik.ik_link_name='Link6';ik.robot_state=state(seed)
            ik.pose_stamped.header.frame_id=frame;ik.pose_stamped.pose=pose_msg(t)
            future=cli.call_async(req);rclpy.spin_until_future_complete(node,future,timeout_sec=4)
            assert future.done(),'Service timeout'
            res=future.result();success=res.error_code.val==1
            row=dict(case=label,error_code=res.error_code.val,success=success)
            if success:
                js=res.solution.joint_state
                q=np.array([js.position[js.name.index(f'joint{i}')] for i in range(1,7)])
                actual=model.fk(q)
                pe=float(np.linalg.norm(actual[:3,3]-t[:3,3]))
                ae=float(Rotation.from_matrix(t[:3,:3]@actual[:3,:3].T).magnitude())
                assert model.valid(q) and pe<=.001 and ae<=np.deg2rad(.5)
                row.update(position_error_m=pe,angle_error_rad=ae,q_rad=q.tolist())
            if expected is not None:assert success==expected,(label,row)
            rows.append(row)
        result=dict(passed=True,targets=len(rows),records=rows,
            note='Read-only endpoint validation; unknown solver failures are not unreachable labels; no motion call')
        out=ROOT/'data/reachability/inspection-ab-20261105-final/prior-service-test.json'
        out.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
        print(json.dumps(result,ensure_ascii=False,indent=2))
    finally:node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
