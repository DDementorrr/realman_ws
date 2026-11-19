#!/usr/bin/env python3
"""地图辅助 IK 服务：返回关节解，不发布运动。

输入仅接受 base_link 到 Link6 的完整位姿；相机外参由调用方转换。
复用标准 GetPositionIK 接口，保留原生 /compute_ik，离线验收后显式接入。
"""
import argparse
import copy
import json
import sys
import threading
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import MoveItErrorCodes

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts/reachability'))
from model import RM65Model, pose_matrix
from maps import MapQuery
from run import load_config, metadata, read_raw


class Prior:
    def __init__(self,args):
        self.args=args
        cfg=load_config(args.config)
        self.model=RM65Model(cfg)
        manifest=json.loads((args.data/'manifest.json').read_text())
        if metadata(cfg,self.model)['fingerprint']!=manifest['fingerprint']:
            raise RuntimeError('Stale model/map provenance')
        self.raw=read_raw(args.data)
        with np.load(args.data/f'{args.kind}.npz',allow_pickle=False) as d:
            self.reach_map=MapQuery(d,self.raw['q'],self.raw['pose'],cfg,args.kind,self.model)
        self.node=rclpy.create_node('reachability_prior_ik')
        self.backend=self.node.create_client(GetPositionIK,args.backend,callback_group=ReentrantCallbackGroup())
        self.service=self.node.create_service(GetPositionIK,args.service,self.solve,
                                              callback_group=MutuallyExclusiveCallbackGroup())
        self.node.get_logger().info(f'Read-only IK service {args.service} -> {args.backend}; group={args.group}, no motion interfaces')

    def solve(self,request,response):
        started=time.perf_counter()
        response.error_code.val=MoveItErrorCodes.NO_IK_SOLUTION
        ik=request.ik_request
        if (ik.group_name!=self.args.group or ik.ik_link_name not in ('','Link6') or
                ik.pose_stamped.header.frame_id!='base_link' or ik.pose_stamped_vector):
            response.error_code.val=MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS
            return response
        p=ik.pose_stamped.pose
        try:
            target=pose_matrix([p.position.x,p.position.y,p.position.z,
                p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])
        except ValueError:
            response.error_code.val=MoveItErrorCodes.INVALID_GOAL_CONSTRAINTS
            return response
        names=ik.robot_state.joint_state.name
        if not all(f'joint{i}' in names for i in range(1,7)):
            response.error_code.val=MoveItErrorCodes.INVALID_ROBOT_STATE
            return response
        current=np.array([ik.robot_state.joint_state.position[names.index(f'joint{i}')] for i in range(1,7)])
        if not np.isfinite(current).all():
            response.error_code.val=MoveItErrorCodes.INVALID_ROBOT_STATE
            return response
        if not self.backend.service_is_ready():
            response.error_code.val=MoveItErrorCodes.FAILURE
            return response
        # 先试当前反馈构型，未解出才查地图，避免近距离目标徒增检索开销。
        candidates=[current]
        rng=np.random.default_rng(6505)
        calls=0;used_map=False
        while candidates and calls<6 and time.perf_counter()-started<self.args.budget:
            seed=candidates.pop(0)
            forwarded=copy.deepcopy(request)
            forwarded.ik_request.avoid_collisions=True
            js=forwarded.ik_request.robot_state.joint_state
            for i in range(6):js.position[names.index(f'joint{i+1}')]=float(seed[i])
            forwarded.ik_request.timeout.sec=0
            forwarded.ik_request.timeout.nanosec=50_000_000
            event=threading.Event()
            future=self.backend.call_async(forwarded)
            future.add_done_callback(lambda f:event.set())
            calls+=1
            remaining=max(0.,self.args.budget-(time.perf_counter()-started))
            if not event.wait(timeout=remaining):
                self.backend.remove_pending_request(future)
                break
            result=future.result()
            if result is not None and result.error_code.val==MoveItErrorCodes.SUCCESS:
                solved=result.solution.joint_state
                if all(f'joint{i}' in solved.name for i in range(1,7)):
                    q=np.array([solved.position[solved.name.index(f'joint{i}')] for i in range(1,7)])
                    actual=self.model.fk(q)
                    pe=np.linalg.norm(actual[:3,3]-target[:3,3])
                    ae=Rotation.from_matrix(target[:3,:3]@actual[:3,:3].T).magnitude()
                    if pe<=.001 and ae<=np.deg2rad(.5) and self.model.valid(q):
                        response.solution=result.solution
                        response.error_code=result.error_code
                        break
            if not used_map:
                used_map=True
                proposed=self.reach_map.seeds(target,32)
                picked=[]
                for q in proposed:
                    actual=self.model.fk(q)
                    pe=np.linalg.norm(actual[:3,3]-target[:3,3])
                    ae=Rotation.from_matrix(target[:3,:3]@actual[:3,:3].T).magnitude()
                    if (pe<=.10 and ae<=np.deg2rad(45) and self.model.valid(q) and
                            all(np.max(np.abs(q-old))>=.15 for old in picked)):
                        picked.append(q)
                    if len(picked)==4:break
                # 空格只表示未知，仍以近邻初值和固定种子的随机初值兜底。
                candidates=picked+[rng.uniform(*self.model.limits.T) for _ in range(5-len(picked))]
        self.node.get_logger().info(json.dumps(dict(ik_calls=calls,map_queried=used_map,
            success=response.error_code.val==1,seconds=time.perf_counter()-started,
            interpretation='verified_endpoint_only; no path or execution verdict')))
        return response


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,default=ROOT/'scripts/reachability/config/offline.json')
    p.add_argument('--data',type=Path,default=ROOT/'data/reachability/rm65-controller-d455-f120-20261115')
    p.add_argument('--kind',choices=('ordinary','rm4d'),default='rm4d')
    p.add_argument('--group',default='rm_group')
    p.add_argument('--service',default='/reachability/compute_ik')
    p.add_argument('--backend',default='/compute_ik')
    p.add_argument('--budget',type=float,default=1.)
    args=p.parse_args()
    if args.service==args.backend or args.budget<=0:p.error('Distinct service/backend and positive budget required')
    rclpy.init();prior=Prior(args);executor=MultiThreadedExecutor(num_threads=4);executor.add_node(prior.node)
    try:executor.spin()
    except KeyboardInterrupt:pass
    finally:executor.shutdown();prior.node.destroy_node();rclpy.shutdown()

if __name__=='__main__':main()
