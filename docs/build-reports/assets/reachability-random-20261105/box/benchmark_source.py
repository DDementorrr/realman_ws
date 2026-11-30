#!/usr/bin/env python3
"""Paired history-waypoint MoveIt benchmark. Execution is explicitly simulation-only.

Native pose constraints are compared with current-seed / map-seed GetPositionIK
using the SAME MoveIt KDL service, OMPL planner, limits, residuals and path audit.
Never imports the real robot driver and never publishes MoveJ/CANFD commands.
"""
import argparse
import csv
import json
import os
import sys
import time
from pathlib import Path

import numpy as np
import yaml
import fcl
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts/reachability'))
from model import RM65Model, as_pose, digest
from maps import MapQuery
from run import load_config, read_raw, metadata

import rclpy
from rclpy.action import ActionClient
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, OrientationConstraint, PositionConstraint, RobotState, CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import GetMotionPlan, GetPositionIK, ApplyPlanningScene, GetPlanningScene
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive

NAMES = [f'joint{i}' for i in range(1, 7)]
MODES = ('native_pose', 'current_seed_kdl', 'ordinary_prior_kdl', 'rm4d_prior_kdl')
POS_TOL, ANG_TOL = .001, np.deg2rad(.5)


def pose_msg(target):
    p = as_pose(target)
    msg = Pose()
    msg.position.x, msg.position.y, msg.position.z = map(float, p[:3])
    msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w = map(float, p[3:])
    return msg


def state(q):
    msg = RobotState()
    msg.is_diff = True
    msg.joint_state = JointState(name=NAMES, position=np.asarray(q).tolist())
    return msg


def joint_goal(q):
    c = Constraints()
    c.joint_constraints = [JointConstraint(joint_name=n, position=float(v), tolerance_above=1e-5,
        tolerance_below=1e-5, weight=1.) for n, v in zip(NAMES, q)]
    return c


def pose_goal(target):
    c = Constraints()
    pc = PositionConstraint()
    pc.header.frame_id, pc.link_name, pc.weight = 'base_link', 'Link6', 1.
    pc.constraint_region.primitives = [SolidPrimitive(type=SolidPrimitive.SPHERE, dimensions=[POS_TOL])]
    p = pose_msg(target)
    center = Pose()
    center.orientation.w = 1.
    center.position = p.position
    pc.constraint_region.primitive_poses = [center]
    oc = OrientationConstraint()
    oc.header.frame_id, oc.link_name, oc.weight = 'base_link', 'Link6', 1.
    oc.orientation = p.orientation
    # Inscribe the rotation-vector box in the final SO(3) tolerance ball.
    oc.parameterization = OrientationConstraint.ROTATION_VECTOR
    oc.absolute_x_axis_tolerance = oc.absolute_y_axis_tolerance = oc.absolute_z_axis_tolerance = float(ANG_TOL/np.sqrt(3))
    c.position_constraints, c.orientation_constraints = [pc], [oc]
    return c


class Bench:
    def __init__(self, args):
        self.args = args
        self.cfg = load_config(ROOT / 'scripts/reachability/config/offline.json')
        self.model = RM65Model(self.cfg)
        self.dataset = ROOT / 'data/reachability/offline-rm65b-standard'
        manifest = json.loads((self.dataset / 'manifest.json').read_text())
        if metadata(self.cfg, self.model)['fingerprint'] != manifest['fingerprint']:
            raise RuntimeError('Map provenance mismatch; do not use stale maps')
        tick = time.perf_counter()
        self.raw = read_raw(self.dataset)
        self.maps = {}
        for kind in ('ordinary', 'rm4d'):
            with np.load(self.dataset / f'{kind}.npz', allow_pickle=False) as data:
                self.maps[kind] = MapQuery(data, self.raw['q'], self.raw['pose'], self.cfg, kind, self.model)
        self.load_seconds = time.perf_counter() - tick
        self.node = rclpy.create_node('inspection_map_moveit_benchmark',
            parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.plan_client = self.node.create_client(GetMotionPlan, '/plan_kinematic_path')
        self.ik_client = self.node.create_client(GetPositionIK, '/compute_ik')
        self.execute_client = ActionClient(self.node, ExecuteTrajectory, '/execute_trajectory')
        for cli in (self.plan_client, self.ik_client):
            if not cli.wait_for_service(timeout_sec=30):
                raise RuntimeError(f'{cli.srv_name} unavailable')
        self.joints, self.joint_tick = None, 0.
        self.subscription = self.node.create_subscription(JointState, '/joint_states', self.on_joints,
                                                         qos_profile_sensor_data)
        self.simulation_guard()
        self.obstacle = None
        # Always clear this benchmark's previous box when replaying an empty scene.
        cli=self.node.create_client(ApplyPlanningScene,'/apply_planning_scene')
        if not cli.wait_for_service(timeout_sec=10):raise RuntimeError('PlanningScene service missing')
        get_scene=self.node.create_client(GetPlanningScene,'/get_planning_scene')
        if not get_scene.wait_for_service(timeout_sec=10):raise RuntimeError('Cannot inspect previous scene')
        query=GetPlanningScene.Request()
        query.components.components=PlanningSceneComponents.WORLD_OBJECT_NAMES
        scene=self.call(get_scene,query,5.)
        if scene is None:raise RuntimeError('Cannot read previous test scene')
        if any(o.id=='reachability_benchmark_box' for o in scene.scene.world.collision_objects):
            req=ApplyPlanningScene.Request();req.scene.is_diff=True
            obj=CollisionObject();obj.id='reachability_benchmark_box';obj.header.frame_id='base_link'
            obj.operation=CollisionObject.REMOVE
            req.scene.world.collision_objects=[obj]
            res=self.call(cli,req,5.)
            if res is None or not res.success:raise RuntimeError('Cannot clear previous test obstacle')
        if args.obstacle:
            self.obstacle = fcl.CollisionObject(fcl.Box(.14,.30,.40),fcl.Transform(np.eye(3),np.array([.30,0.,.25])))
            cli=self.node.create_client(ApplyPlanningScene,'/apply_planning_scene')
            if not cli.wait_for_service(timeout_sec=10):raise RuntimeError('PlanningScene service missing')
            req=ApplyPlanningScene.Request();req.scene.is_diff=True
            obj=CollisionObject();obj.id='reachability_benchmark_box';obj.header.frame_id='base_link'
            obj.operation=CollisionObject.ADD
            obj.primitives=[SolidPrimitive(type=SolidPrimitive.BOX,dimensions=[.14,.30,.40])]
            pos=Pose();pos.position.x=.30;pos.position.z=.25;pos.orientation.w=1.
            obj.primitive_poses=[pos];req.scene.world.collision_objects=[obj]
            res=self.call(cli,req,5.)
            if res is None or not res.success:raise RuntimeError('Cannot add test obstacle')
        self.rows = []
        self.trajectories = []

    def simulation_guard(self):
        # Only this isolated test domain is permitted, even for planning.
        if os.environ.get('ROS_DOMAIN_ID') != '86':
            raise RuntimeError('Use isolated ROS_DOMAIN_ID=86 for this simulation benchmark')
        from rcl_interfaces.srv import GetParameters
        cli = self.node.create_client(GetParameters, '/move_group/get_parameters')
        if not cli.wait_for_service(timeout_sec=10):
            raise RuntimeError('Cannot check MoveIt clock')
        req = GetParameters.Request(names=['use_sim_time'])
        res = self.call(cli, req, 5.)
        if res is None or not res.values[0].bool_value:
            raise RuntimeError('MoveIt must use simulated time')
        nodes = {name for name, ns in self.node.get_node_names_and_namespaces()}
        if 'rm_driver' in nodes or 'rm_control' in nodes:
            raise RuntimeError('Hardware-facing nodes found; stop test')
        if self.args.execute_sim:
            from controller_manager_msgs.srv import ListControllers
            cli = self.node.create_client(ListControllers, '/controller_manager/list_controllers')
            if not cli.wait_for_service(timeout_sec=10):
                raise RuntimeError('Gazebo ros2_control manager required')
            res = self.call(cli, ListControllers.Request(), 5.)
            if not res or not any(c.name == 'rm65b_arm_controller' and c.state == 'active' for c in res.controller):
                raise RuntimeError('Expected active simulated arm controller')
            if not self.execute_client.wait_for_server(timeout_sec=10):
                raise RuntimeError('ExecuteTrajectory unavailable')

    def on_joints(self, msg):
        if all(n in msg.name for n in NAMES):
            self.joints = np.array([msg.position[msg.name.index(n)] for n in NAMES])
            self.joint_tick = time.monotonic()

    def current(self):
        stop = time.monotonic() + 3.
        while time.monotonic() < stop:
            rclpy.spin_once(self.node, timeout_sec=.02)
            if self.joints is not None and time.monotonic() - self.joint_tick < .2:
                return self.joints.copy()
        raise RuntimeError('No fresh actual simulated joints')

    def call(self, client, request, timeout):
        fut = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=timeout)
        if not fut.done():
            client.remove_pending_request(fut)
            return None
        return fut.result()

    def errors(self, q, target):
        t = self.model.fk(q)
        return (float(np.linalg.norm(t[:3, 3]-target[:3, 3])),
                float(Rotation.from_matrix(target[:3, :3] @ t[:3, :3].T).magnitude()))

    def accepted(self, q, target):
        pe, ae = self.errors(q, target)
        return self.valid(q) and pe <= POS_TOL and ae <= ANG_TOL

    def valid(self,q):
        if not self.model.valid(q):return False
        return self.environment_clear()

    def environment_clear(self):
        # model.valid/collision_mask updates every link FCL transform first.
        if self.obstacle is None:return True
        return not any(fcl.collide(o,self.obstacle,self.model.request,fcl.CollisionResult()) for o in self.model.objects)

    def map_seeds(self, kind, target):
        # Full-pose filters apply to the proposed seeds, not a changed final IK tolerance.
        candidates = self.maps[kind].seeds(target, 32)
        scored = []
        for q in candidates:
            pe, ae = self.errors(q, target)
            if pe <= .10 and ae <= np.deg2rad(45) and self.model.valid(q):
                scored.append((pe/.05 + ae/np.deg2rad(15), q))
        picked = []
        for score, q in sorted(scored, key=lambda x: x[0]):
            # Keep distinct joint branches; no wrapping across finite joint limits.
            if all(np.max(np.abs(q - old)) >= .15 for old in picked):
                picked.append(q)
            if len(picked) == 4:
                break
        return picked

    def kdl(self, target, seed):
        req = GetPositionIK.Request()
        req.ik_request.group_name, req.ik_request.ik_link_name = 'rm65_arm', 'Link6'
        req.ik_request.pose_stamped = PoseStamped()
        req.ik_request.pose_stamped.header.frame_id = 'base_link'
        req.ik_request.pose_stamped.pose = pose_msg(target)
        req.ik_request.robot_state = state(seed)
        req.ik_request.avoid_collisions = True
        req.ik_request.timeout.nanosec = 50_000_000
        res = self.call(self.ik_client, req, 1.)
        if res is None or res.error_code.val != 1:
            return None
        js = res.solution.joint_state
        q = np.array([js.position[js.name.index(n)] for n in NAMES])
        return q if self.accepted(q, target) else None

    def plan(self, start, constraints, seconds):
        req = GetMotionPlan.Request()
        m = req.motion_plan_request
        m.group_name, m.pipeline_id, m.planner_id = 'rm65_arm', 'ompl', 'RRTConnectkConfigDefault'
        m.num_planning_attempts = 1
        m.allowed_planning_time = float(max(.01, seconds))
        m.max_velocity_scaling_factor = m.max_acceleration_scaling_factor = self.args.scaling
        m.start_state = state(start)
        m.goal_constraints = [constraints]
        return self.call(self.plan_client, req, max(3., seconds+2.))

    def audit(self, trajectory, start, target=None):
        jt = trajectory.joint_trajectory
        if not jt.points or not all(n in jt.joint_names for n in NAMES):
            return dict(passed=False, reason='empty_or_wrong_joints', checked=0)
        qs = np.array([[p.positions[jt.joint_names.index(n)] for n in NAMES] for p in jt.points])
        if np.max(np.abs(qs[0] - start)) > .01:
            return dict(passed=False, reason='start_mismatch', checked=0)
        checked = 0
        for a, b in zip(np.vstack([start, qs[:-1]]), qs):
            steps = max(1, int(np.ceil(np.max(np.abs(b-a))/.02)))
            for fraction in np.linspace(0., 1., steps+1):
                checked += 1
                q = a + fraction*(b-a)
                if not np.all((q >= self.model.limits[:,0]) & (q <= self.model.limits[:,1])):
                    return dict(passed=False, reason='interpolated_limit', checked=checked)
                mask = self.model.collision_mask(q)
                if mask:
                    return dict(passed=False, reason='interpolated_collision', checked=checked, collision_mask=int(mask))
                if not self.environment_clear():
                    return dict(passed=False,reason='interpolated_environment_collision',checked=checked)
        pe, ae = self.errors(qs[-1], target) if target is not None else (0., 0.)
        return dict(passed=bool(pe <= POS_TOL and ae <= ANG_TOL), checked=checked,
                    position_error_m=pe, angle_error_rad=ae, reason='ok' if pe<=POS_TOL and ae<=ANG_TOL else 'residual')

    def execute(self, trajectory, target=None):
        if not self.args.execute_sim:
            raise RuntimeError('Simulation execution flag required')
        goal = ExecuteTrajectory.Goal(trajectory=trajectory)
        tick = time.perf_counter()
        fut = self.execute_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=5.)
        handle = fut.result() if fut.done() else None
        if handle is None or not handle.accepted:
            return dict(success=False, seconds=time.perf_counter()-tick, reason='action_rejected')
        fut = handle.get_result_async()
        last = trajectory.joint_trajectory.points[-1].time_from_start
        timeout = last.sec + last.nanosec*1e-9 + 15.
        # Spin in short intervals so feedback subscriptions and cancellation remain responsive.
        deadline = time.monotonic()+timeout
        while not fut.done() and time.monotonic()<deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
        if not fut.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=3.)
            raise RuntimeError('Simulation execution timeout; cancelled, stop benchmark')
        res = fut.result().result
        measured = self.current()
        pe, ae = self.errors(measured, target) if target is not None else (0.,0.)
        return dict(success=bool(res.error_code.val == 1 and (target is None or self.accepted(measured,target))),
            error_code=res.error_code.val, seconds=time.perf_counter()-tick, actual_q_rad=measured.tolist(),
            position_error_m=pe, angle_error_rad=ae)

    def reset(self, start):
        current = self.current()
        if np.max(np.abs(current-start)) < .002:
            return
        res = self.plan(current, joint_goal(start), 2.)
        if res is None or res.motion_plan_response.error_code.val != 1:
            raise RuntimeError('Cannot plan reset to paired start')
        traj = res.motion_plan_response.trajectory
        if not self.audit(traj, current)['passed']:
            raise RuntimeError('Reset path failed strict audit')
        ex = self.execute(traj)
        if not ex['success'] or np.max(np.abs(self.current()-start)) > .01:
            raise RuntimeError('Failed reset to paired actual start')

    def trial(self, case, mode, repeat, execution=False):
        start, target = np.array(case['start_q_rad']), np.array(case['target_matrix'])
        if execution:
            self.reset(start)  # Excluded from measured trial; both arms begin from same actual q.
            start = self.current()
        t0 = time.perf_counter()
        row = dict(case_id=case['id'], source=case['source'], repeat=repeat, mode=mode, execution_trial=execution,
            map_hit=None, map_candidates=0, map_ms=0., ik_calls=0 if mode!='native_pose' else None,
            ik_ms=0., planning_calls=0, planning_ms=0., validation_ms=0., path_pass=False,
            endpoint_pass=False, execution_pass=None, execution_ms=None, reason='unresolved_budget')
        raw_rng = np.random.default_rng(np.random.SeedSequence([9065,case['id'],repeat]))
        fallback = [start, np.zeros(6), *list(raw_rng.uniform(*self.model.limits.T, size=(4,6)))]
        seeds = fallback
        if mode.endswith('_prior_kdl'):
            kind = mode.split('_')[0]
            tick = time.perf_counter()
            row['map_hit'] = self.maps[kind].hit(target)
            candidates = self.map_seeds(kind, target)
            row['map_candidates'] = len(candidates)
            seeds = candidates + fallback[:6-len(candidates)]
            row['map_ms'] = (time.perf_counter()-tick)*1000
        if mode == 'native_pose':
            seeds = [None]*6  # Same external planning-attempt cap, same total time budget.
        trajectory = None
        for seed in seeds:
            remaining = self.args.budget - (time.perf_counter()-t0)
            if remaining <= .01:
                break
            if mode == 'native_pose':
                constraints = pose_goal(target)
            else:
                tick = time.perf_counter()
                row['ik_calls'] += 1
                q = self.kdl(target, seed)
                row['ik_ms'] += (time.perf_counter()-tick)*1000
                if q is None:
                    continue
                row['endpoint_pass'] = True
                constraints = joint_goal(q)
            tick = time.perf_counter()
            response = self.plan(start, constraints, self.args.budget-(time.perf_counter()-t0))
            row['planning_ms'] += (time.perf_counter()-tick)*1000
            row['planning_calls'] += 1
            if response is None or response.motion_plan_response.error_code.val != 1:
                row['reason'] = 'planning_unsolved'
                continue
            candidate = response.motion_plan_response.trajectory
            jt = candidate.joint_trajectory
            if jt.points:
                q = np.array([jt.points[-1].positions[jt.joint_names.index(n)] for n in NAMES])
                row['endpoint_pass'] = row['endpoint_pass'] or bool(self.accepted(q,target))
            tick = time.perf_counter()
            audit = self.audit(candidate, start, target)
            row['validation_ms'] += (time.perf_counter()-tick)*1000
            row['audit'] = audit
            if audit['passed']:
                trajectory = candidate
                row['endpoint_pass'] = row['path_pass'] = True
                row['reason'] = 'verified_sampled_path'
                break
            row['reason'] = audit['reason']
        row['solve_ms'] = (time.perf_counter()-t0)*1000
        row['budget_overrun'] = row['solve_ms'] > self.args.budget*1000+50
        if trajectory is not None:
            self.trajectories.append(dict(case_id=row['case_id'],mode=mode,repeat=repeat,execution_trial=execution,
                joint_names=list(trajectory.joint_trajectory.joint_names),
                points=[dict(positions=list(p.positions),velocities=list(p.velocities),
                    accelerations=list(p.accelerations),time_s=p.time_from_start.sec+p.time_from_start.nanosec*1e-9)
                    for p in trajectory.joint_trajectory.points]))
            end = trajectory.joint_trajectory.points[-1].time_from_start
            row['trajectory_duration_s'] = end.sec+end.nanosec*1e-9
            row['trajectory_points'] = len(trajectory.joint_trajectory.points)
            if execution:
                ex = self.execute(trajectory,target)
                row['execution'] = ex
                row['execution_pass'] = ex['success']
                row['execution_ms'] = ex['seconds']*1000
        row['total_ms'] = row['solve_ms']+(row['execution_ms'] or 0.)
        if trajectory is not None:
            qs=np.array([[p.positions[trajectory.joint_trajectory.joint_names.index(n)] for n in NAMES]
                         for p in trajectory.joint_trajectory.points])
            row['joint_path_length_rad']=float(np.linalg.norm(np.diff(qs,axis=0),axis=1).sum())
            row['max_joint_travel_rad']=float(np.abs(np.diff(qs,axis=0)).sum(axis=0).max())
        self.rows.append(row)
        self.save()
        print(f"case={case['id']} repeat={repeat} {mode} execute={execution} path={row['path_pass']} exec={row['execution_pass']} solve={row['solve_ms']:.2f}ms",flush=True)

    def save(self):
        self.args.results.mkdir(parents=True, exist_ok=True)
        path = self.args.results/'records.json'
        path.write_text(json.dumps(self.rows,ensure_ascii=False,indent=2)+'\n')
        (self.args.results/'trajectories.json').write_text(json.dumps(self.trajectories,ensure_ascii=False)+'\n')
        fields = sorted(set().union(*(r.keys() for r in self.rows))-{'audit','execution'})
        with (self.args.results/'per_trial.csv').open('w',newline='') as f:
            w = csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(self.rows)

    def run(self):
        source = ROOT/'reaman-inspection/ros2_ws/src/inspection_pkg/config/waypoints.yaml'
        content = yaml.safe_load(source.read_text())
        states = [('home',content['home'])]+[(p['name'],p['joints']) for p in content['waypoints']]
        cases=[]
        for i,(sn,sq) in enumerate(states):
            for j,(tn,tq) in enumerate(states):
                if i==j: continue
                if not self.model.valid(np.array(sq)) or not self.model.valid(np.array(tq)):
                    raise ValueError('Historical point violates current limits/collision model')
                cases.append(dict(id=len(cases),source=f'{sn} -> {tn}',start_q_rad=sq,
                    target_pose_xyzw=as_pose(self.model.fk(tq)).tolist(),target_matrix=self.model.fk(tq).tolist()))
        if self.args.random_targets:
            rng=np.random.default_rng(self.args.seed)
            cases=[]
            witnesses=[]
            for index in range(self.args.random_targets):
                group=index%3
                while True:
                    q=rng.uniform(*self.model.limits.T)
                    if group==1:q[0]=rng.choice([-1,1])*(self.model.limits[0,1]-rng.uniform(0,.005))
                    elif group==2:q[4]=rng.uniform(-1e-4,1e-4)
                    if self.valid(q):break
                while True:
                    start=rng.uniform(*self.model.limits.T)
                    if self.valid(start):break
                target=self.model.fk(q)
                cases.append(dict(id=index,source=('random_uniform','random_joint1_boundary','random_wrist_singular')[group],
                    start_q_rad=start.tolist(),target_pose_xyzw=as_pose(target).tolist(),target_matrix=target.tolist()))
                witnesses.append(dict(case_id=index,q_rad=q.tolist(),position_distance_m=float(np.linalg.norm(
                    self.model.fk(start)[:3,3]-target[:3,3]))))
            (self.args.results/'scoring_witnesses.json').parent.mkdir(parents=True,exist_ok=True)
            (self.args.results/'scoring_witnesses.json').write_text(json.dumps(witnesses,indent=2)+'\n')
        self.args.results.mkdir(parents=True,exist_ok=True)
        (self.args.results/'cases.json').write_text(json.dumps(dict(source='independent_fk_generator' if self.args.random_targets else str(source.relative_to(ROOT)),
            sha256=digest(Path(__file__)) if self.args.random_targets else digest(source),cases=cases,seed=self.args.seed if self.args.random_targets else None,
            obstacle=self.args.obstacle,warning='Independent random FK witnesses are saved for scoring only; never solver seeds.' if self.args.random_targets else 'Historical recorded waypoints; no complete现场 trajectory/photo log delivered. Target-generating q is not a seed.'),ensure_ascii=False,indent=2)+'\n')
        # Warm up each backend, using an unrelated simulator ready pose.
        ready=np.array([0,.5,-1,0,.5,0]);t=self.model.fk(ready)
        self.kdl(t,np.zeros(6));self.plan(ready,joint_goal(ready),.2)
        for repeat in range(self.args.repeats):
            for case in cases:
                # Rotate method order to reduce fixed warm-cache/thermal bias.
                order=list(MODES);shift=(repeat+case['id'])%len(order);order=order[shift:]+order[:shift]
                for mode in order:self.trial(case,mode,repeat)
        if self.args.execute_sim:
            for case in cases[:self.args.execute_cases]:
                for mode in MODES:self.trial(case,mode,self.args.repeats,True)
        summary={}
        for phase in ('planning','simulation_execution'):
            summary[phase]={}
            for mode in MODES:
                rows=[r for r in self.rows if r['mode']==mode and r['execution_trial']==(phase=='simulation_execution')]
                if not rows:continue
                values=[r['solve_ms'] for r in rows]
                summary[phase][mode]=dict(trials=len(rows),endpoint_pass=sum(r['endpoint_pass'] for r in rows),
                    path_pass=sum(r['path_pass'] for r in rows),execution_pass=sum(r['execution_pass'] is True for r in rows),
                    solve_p50_ms=float(np.percentile(values,50)),solve_p95_ms=float(np.percentile(values,95)),
                    total_p50_ms=float(np.percentile([r['total_ms'] for r in rows],50)),
                    total_p95_ms=float(np.percentile([r['total_ms'] for r in rows],95)),
                    mean_ik_calls=None if mode=='native_pose' else float(np.mean([r['ik_calls'] for r in rows])),
                    mean_candidates=float(np.mean([r['map_candidates'] for r in rows])))
        output=dict(scope='bare arm empty-scene simulation; historical inspection flange targets, not visual task replay',
            budget_seconds=self.args.budget,max_external_ik_calls=6,ik_timeout_s=.05,
            position_tolerance_m=POS_TOL,orientation_tolerance_rad=float(ANG_TOL),
            collision_audit='all 15 nonadjacent triangle mesh pairs, interpolation max joint increment 0.02 rad; discrete check, not CCD',
            map_load_seconds=self.load_seconds,ros_domain_id=os.environ.get('ROS_DOMAIN_ID'),
            scaling=self.args.scaling,native_internal_ik_count='not instrumented; unknown',
            summaries=summary)
        if self.args.random_targets:output['scope']='independent collision-free FK targets and independently randomized collision-free starts; full 6D; no motion execution by default'
        output['random_targets']=self.args.random_targets
        output['obstacle']=self.args.obstacle
        (self.args.results/'summary.json').write_text(json.dumps(output,ensure_ascii=False,indent=2)+'\n')
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(1,2,figsize=(13,4.5))
        for ax,phase in zip(axes,('planning','simulation_execution')):
            group=summary[phase]
            if group:
                ax.bar(range(len(group)),[x['solve_p50_ms'] if phase=='planning' else x['total_p50_ms'] for x in group.values()])
                ax.set_xticks(range(len(group)),group.keys(),rotation=25,ha='right')
                ax.set_ylabel('median ms');ax.set_title(phase);ax.grid(axis='y',alpha=.2)
        fig.tight_layout();fig.savefig(self.args.results/'comparison.png',dpi=160);plt.close(fig)
        print(json.dumps(output,indent=2))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--results',type=Path,default=ROOT/'data/reachability/inspection-ab-20261105-final')
    p.add_argument('--repeats',type=int,default=3)
    p.add_argument('--budget',type=float,default=2.)
    p.add_argument('--scaling',type=float,default=.3)
    p.add_argument('--execute-sim',action='store_true')
    p.add_argument('--execute-cases',type=int,default=2)
    p.add_argument('--random-targets',type=int,default=0)
    p.add_argument('--seed',type=int,default=20261105)
    p.add_argument('--obstacle',action='store_true',help='Add a fixed FCL/MoveIt box for this isolated simulation')
    args=p.parse_args()
    if args.repeats<1 or args.budget<=0 or not 0<args.scaling<=1:
        p.error('Invalid repeats/budget/scaling')
    rclpy.init()
    bench=None
    try:
        bench=Bench(args);bench.run()
    finally:
        if bench:bench.node.destroy_node()
        rclpy.shutdown()

if __name__=='__main__':main()
