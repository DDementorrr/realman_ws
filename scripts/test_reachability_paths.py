#!/usr/bin/env python3
"""Small MoveIt plan-only trial from explicit joint starts to offline-verified IK goals."""
import json
import sys
import time
import argparse
from pathlib import Path

import numpy as np
import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, RobotState
from sensor_msgs.msg import JointState

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts/reachability'))
from model import RM65Model, as_pose
from run import load_config

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', type=Path, default=ROOT/'data/reachability/offline-rm65b-standard/path-benchmark.json')
    args = parser.parse_args()
    rng = np.random.default_rng(4565)
    model = RM65Model(load_config(ROOT/'scripts/reachability/config/offline.json'))
    witness = None
    while witness is None:
        q = rng.uniform(*model.limits.T)
        if model.valid(q): witness = q
    target = model.fk(witness)
    starts = []
    while len(starts) < 3:
        q = rng.uniform(*model.limits.T)
        if model.valid(q): starts.append(q)
    ik_solutions = []
    for seed in [*starts, *[rng.uniform(*model.limits.T) for _ in range(20)]]:
        result = model.ik(target, [seed])['solution']
        if result is not None and all(np.linalg.norm(result['q']-x) > .1 for x in ik_solutions):
            ik_solutions.append(np.asarray(result['q']))
        if len(ik_solutions) == 2: break
    if not ik_solutions:
        raise RuntimeError('No independently verified IK goal candidate')
    rclpy.init()
    node = rclpy.create_node('reachability_path_probe')
    client = ActionClient(node, MoveGroup, '/move_action')
    if not client.wait_for_server(timeout_sec=15):
        raise RuntimeError('MoveGroup action unavailable')
    rows = []
    for si, start in enumerate(starts):
        for gi, goal_q in enumerate(ik_solutions):
            goal = MoveGroup.Goal()
            req = goal.request
            req.group_name = 'rm65_arm'
            req.pipeline_id = 'ompl'
            req.planner_id = 'RRTConnectkConfigDefault'
            req.num_planning_attempts = 1
            req.allowed_planning_time = 2.0
            req.max_velocity_scaling_factor = .1
            req.max_acceleration_scaling_factor = .1
            req.start_state = RobotState()
            req.start_state.is_diff = True
            req.start_state.joint_state = JointState(name=[f'joint{i}' for i in range(1,7)],
                                                       position=start.tolist())
            c = Constraints()
            for j, value in enumerate(goal_q):
                jc = JointConstraint(joint_name=f'joint{j+1}', position=float(value),
                    tolerance_above=.005, tolerance_below=.005, weight=1.0)
                c.joint_constraints.append(jc)
            req.goal_constraints = [c]
            goal.planning_options.plan_only = True
            goal.planning_options.look_around = False
            goal.planning_options.replan = False
            tick = time.perf_counter()
            accepted = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(node, accepted, timeout_sec=10)
            handle = accepted.result()
            if handle is None or not handle.accepted:
                rows.append(dict(start_id=si, goal_id=gi, success=False, error='goal_rejected', seconds=time.perf_counter()-tick))
                continue
            result_future = handle.get_result_async()
            rclpy.spin_until_future_complete(node, result_future, timeout_sec=15)
            elapsed = time.perf_counter()-tick
            wrapped = result_future.result()
            if wrapped is None:
                handle.cancel_goal_async()
                rows.append(dict(start_id=si, goal_id=gi, success=False, error='timeout', seconds=elapsed))
                continue
            res = wrapped.result
            traj = res.planned_trajectory.joint_trajectory
            rows.append(dict(start_id=si, goal_id=gi, success=res.error_code.val == 1 and bool(traj.points),
                error_code=res.error_code.val, seconds=elapsed, trajectory_points=len(traj.points),
                start_q_rad=start.tolist(), goal_q_rad=goal_q.tolist()))
    result = dict(scene='empty Gazebo world, fixed base, no tools/camera', planner='MoveIt OMPL RRTConnect',
        plan_only=True, target_pose_base_to_Link6_xyzw=as_pose(target).tolist(),
        ik_candidates=len(ik_solutions), start_states=len(starts), attempts=rows,
        success=sum(r.get('success', False) for r in rows), total=len(rows),
        warning='Endpoint IK success and collision-free path planning are reported separately; this is not task/environment validation.')
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    node.destroy_node(); rclpy.shutdown()

if __name__ == '__main__': main()
