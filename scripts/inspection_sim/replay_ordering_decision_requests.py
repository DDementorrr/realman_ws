#!/usr/bin/env python3
"""在无 Gazebo 的 MoveIt 仿真服务上交错复验冻结池中的排序决策请求。"""
import argparse
import hashlib
import json
import math
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import (CollisionObject, Constraints, JointConstraint,
                             PlanningScene, RobotState)
from moveit_msgs.srv import (ApplyPlanningScene, GetMotionPlan,
                             GetPositionFK, GetPositionIK, GetStateValidity)
from scipy.spatial.transform import Rotation
from shape_msgs.msg import SolidPrimitive
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState

ROOT = Path(__file__).resolve().parents[2]
NAMES = [f'joint{i}' for i in range(1, 7)]
LIMITS = np.array([3.1, 2.268, 2.355, 3.1, 2.233, 6.28])
EXPECTED_MODEL_SHA256 = '16554a845c886180794b29a4a6d69d47f8216e37b01255f1435dd1b78cd61827'
DELTA_LIMITS = (2.0, 2.6, 3.0)
POSITION_TOLERANCE_M = .001
ANGLE_TOLERANCE_RAD = math.radians(.5)
MARGIN_LIMITS = (.10, .05, .02)


def pose(matrix):
    result = Pose()
    result.position.x, result.position.y, result.position.z = map(float, matrix[:3, 3])
    q = Rotation.from_matrix(matrix[:3, :3]).as_quat()
    result.orientation.x, result.orientation.y, result.orientation.z, result.orientation.w = map(float, q)
    return result


def robot_state(joints):
    return RobotState(is_diff=True, joint_state=JointState(
        name=NAMES, position=list(map(float, joints))))


def base_tf(site, height):
    result = np.eye(4)
    yaw = float(site[2])
    result[:2, :2] = [[math.cos(yaw), -math.sin(yaw)],
                      [math.sin(yaw), math.cos(yaw)]]
    result[:3, 3] = [float(site[0]), float(site[1]), float(height)]
    return result


def load_candidates(path, wanted):
    from run_mobile_inspection import iter_json_array
    found = {}
    for item in iter_json_array(path, 'candidates'):
        candidate_id = item.get('candidate_id')
        if candidate_id in wanted:
            found[candidate_id] = item
            if len(found) == len(wanted):
                break
    missing = wanted - found.keys()
    if missing:
        raise RuntimeError(f'冻结池缺少候选 ID: {sorted(missing)}')
    return found


class Replay:
    def __init__(self):
        self.node = rclpy.create_node('rm4d_ordering_decision_replay')
        specs = [
            ('ik', GetPositionIK, '/compute_ik'),
            ('fk', GetPositionFK, '/compute_fk'),
            ('valid', GetStateValidity, '/check_state_validity'),
            ('plan', GetMotionPlan, '/plan_kinematic_path'),
            ('scene', ApplyPlanningScene, '/apply_planning_scene'),
        ]
        self.clients = {name: self.node.create_client(kind, topic)
                        for name, kind, topic in specs}
        for name, client in self.clients.items():
            if not client.wait_for_service(timeout_sec=30):
                raise RuntimeError(f'MoveIt service unavailable: {name}')
        parameters = self.node.create_client(GetParameters, '/move_group/get_parameters')
        if not parameters.wait_for_service(timeout_sec=10):
            raise RuntimeError('MoveIt parameter service unavailable')
        future = parameters.call_async(GetParameters.Request(names=['robot_description']))
        deadline = time.monotonic() + 10.
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.01)
        if not future.done() or future.result() is None:
            raise RuntimeError('MoveIt robot_description query failed')
        import xml.etree.ElementTree as ET
        description = ET.fromstring(future.result().values[0].string_value)
        self.model_sha256 = hashlib.sha256(
            ET.tostring(description, encoding='unicode').encode()).hexdigest()
        if self.model_sha256 != EXPECTED_MODEL_SHA256:
            raise RuntimeError(f'RM65B/F120/D455 model fingerprint mismatch: {self.model_sha256}')
        self.planner_id = json.loads((ROOT/'config/inspection_planning.json').read_text())['planner_id']
        self.stats = {'planning_calls': 0, 'state_validity_calls': 0}

    def call(self, name, request, timeout=20.):
        future = self.clients[name].call_async(request)
        deadline = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.01)
        if not future.done():
            raise TimeoutError(f'MoveIt {name} service timed out')
        response = future.result()
        if response is None:
            raise RuntimeError(f'MoveIt {name} service returned no response')
        return response

    def set_scene(self, collision_map, site, height):
        from mobile_geometry import FOOTPRINT
        inverse = np.linalg.inv(base_tf(site, height))
        boxes = []
        for box in collision_map['boxes']:
            center = np.asarray(box['center'], dtype=float)
            transform_world = base_tf([center[0], center[1], float(box['yaw'])], center[2])
            transform = inverse @ transform_world
            boxes.append((f"mobile_{box['name']}", transform,
                          np.asarray(box['size'], dtype=float)))
        ground = np.eye(4)
        ground[2, 3] = -.05 - height
        boxes.append(('mobile_ground', ground, np.array([18., 18., .10])))
        chassis = np.eye(4)
        chassis[2, 3] = .05 - height
        boxes.append(('mobile_chassis', chassis, np.array([*FOOTPRINT, .10])))
        scene = PlanningScene(is_diff=True)
        for name, transform, size in boxes:
            item = CollisionObject()
            item.id = name
            item.header.frame_id = 'base_link'
            item.operation = CollisionObject.ADD
            primitive = SolidPrimitive(type=SolidPrimitive.BOX,
                                       dimensions=list(map(float, size)))
            item.primitives = [primitive]
            item.primitive_poses = [pose(transform)]
            scene.world.collision_objects.append(item)
        response = self.call('scene', ApplyPlanningScene.Request(scene=scene))
        if not response.success:
            raise RuntimeError('planning_scene_sync_failed')

    def valid(self, joints):
        self.stats['state_validity_calls'] += 1
        request = GetStateValidity.Request(robot_state=robot_state(joints), group_name='rm_group')
        return bool(self.call('valid', request).valid)

    def fk(self, joints):
        from moveit_msgs.srv import GetPositionFK
        request = GetPositionFK.Request()
        request.header.frame_id = 'base_link'
        request.fk_link_names = ['Link6']
        request.robot_state = robot_state(joints)
        response = self.call('fk', request)
        if response.error_code.val != 1:
            raise RuntimeError(f'FK error {response.error_code.val}')
        item = response.pose_stamped[0].pose
        matrix = np.eye(4)
        matrix[:3, 3] = [item.position.x, item.position.y, item.position.z]
        matrix[:3, :3] = Rotation.from_quat([item.orientation.x, item.orientation.y,
                                             item.orientation.z, item.orientation.w]).as_matrix()
        return matrix

    def ik(self, candidate, seed):
        matrix = np.asarray(candidate['tcp_target_pose'], dtype=float)
        stamped = PoseStamped()
        stamped.header.frame_id = 'base_link'
        stamped.pose = pose(matrix)
        request = GetPositionIK.Request()
        request.ik_request.group_name = 'rm_group'
        request.ik_request.ik_link_name = 'Link6'
        request.ik_request.pose_stamped = stamped
        request.ik_request.robot_state = robot_state(seed)
        request.ik_request.avoid_collisions = True
        request.ik_request.timeout.sec = 0
        request.ik_request.timeout.nanosec = 50_000_000
        started = time.perf_counter()
        response = self.call('ik', request)
        wall_ms = (time.perf_counter() - started) * 1000.
        q = None
        valid = None
        fk_position_error = None
        fk_orientation_error = None
        acceptance_reason = 'moveit_ik_failed'
        if response.error_code.val == 1:
            names = response.solution.joint_state.name
            positions = response.solution.joint_state.position
            q = np.array([positions[names.index(name)] for name in NAMES], dtype=float)
            actual = self.fk(q)
            fk_position_error = float(np.linalg.norm(actual[:3, 3] - matrix[:3, 3]))
            fk_orientation_error = float(Rotation.from_matrix(
                matrix[:3, :3] @ actual[:3, :3].T).magnitude())
            if (fk_position_error > POSITION_TOLERANCE_M or
                    fk_orientation_error > ANGLE_TOLERANCE_RAD):
                acceptance_reason = 'fk_error'
            elif not np.isfinite(q).all() or np.any(np.abs(q) > LIMITS):
                valid = False
                acceptance_reason = 'joint_bounds'
            else:
                valid = self.valid(q)
                acceptance_reason = 'accepted' if valid else 'collision_or_state_invalid'
        return response.error_code.val, q, valid, wall_ms, fk_position_error, fk_orientation_error, acceptance_reason

    @staticmethod
    def joint_goal(joints):
        return Constraints(joint_constraints=[JointConstraint(
            joint_name=name, position=float(value), tolerance_above=1e-5,
            tolerance_below=1e-5, weight=1.) for name, value in zip(NAMES, joints)])

    def plan(self, start, goal):
        request = GetMotionPlan.Request()
        motion = request.motion_plan_request
        motion.group_name = 'rm_group'
        motion.pipeline_id = 'ompl'
        motion.planner_id = self.planner_id
        motion.start_state = robot_state(start)
        motion.goal_constraints = [self.joint_goal(goal)]
        motion.allowed_planning_time = .55
        motion.num_planning_attempts = 1
        motion.max_velocity_scaling_factor = .55
        motion.max_acceleration_scaling_factor = .55
        self.stats['planning_calls'] += 1
        response = self.call('plan', request, timeout=8.)
        result = response.motion_plan_response
        if result.error_code.val != 1 or not result.trajectory.joint_trajectory.points:
            return None, result.error_code.val
        trajectory = result.trajectory.joint_trajectory
        points = np.array([[point.positions[trajectory.joint_names.index(name)]
                            for name in NAMES] for point in trajectory.points])
        return points, result.error_code.val

    def audit(self, points, start):
        values = np.vstack([start, points])
        for first, second in zip(values[:-1], values[1:]):
            count = max(2, int(np.ceil(np.max(np.abs(second-first))/.04))+1)
            for fraction in np.linspace(0., 1., count):
                if not self.valid(first + fraction*(second-first)):
                    return False
        return True


def evaluate(replay, candidate, seed, marker, hand_eye, intrinsics, image_shape, home, visibility_world):
    (code, q, state_valid, ik_wall, fk_position_error,
     fk_orientation_error, acceptance_reason) = replay.ik(candidate, seed)
    row = dict(ik_error_code=code, ik_response_success=(code == 1),
               state_valid=state_valid, ik_client_wall_ms=ik_wall,
               fk_position_error_m=fk_position_error,
               fk_orientation_error_rad=fk_orientation_error,
               ik_acceptance_reason=acceptance_reason,
               view_rejection=None, outbound_path_valid=None,
               inbound_path_valid=None, path_error_codes=None)
    if q is None or not state_valid:
        return row
    stage = int(candidate['degradation_stage'])
    margin = float(np.min(1. - np.abs(q)/LIMITS))
    delta = float(np.max(np.abs(q-home)))
    row.update(solution=q.tolist(), joint_margin=margin, joint_delta_rad=delta)
    if delta > DELTA_LIMITS[stage] or margin < MARGIN_LIMITS[stage]:
        row['view_rejection'] = 'view_degradation_limit'
        return row
    from mobile_geometry import base_tf
    camera_world = (base_tf(candidate['station_pose'], candidate['base_height_m'])
                    @ replay.fk(q) @ hand_eye)
    row['view_rejection'] = visibility_world.visible(marker, camera_world, intrinsics, image_shape)
    if row['view_rejection'] is not None:
        return row
    outbound, out_code = replay.plan(home, q)
    row['outbound_path_valid'] = bool(outbound is not None and replay.audit(outbound, home))
    if row['outbound_path_valid']:
        inbound, in_code = replay.plan(q, home)
        row['inbound_path_valid'] = bool(inbound is not None and replay.audit(inbound, q))
    else:
        in_code = None
        row['inbound_path_valid'] = False
    row['path_error_codes'] = dict(outbound=out_code, inbound=in_code)
    return row


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('case2', 'case3'), required=True)
    parser.add_argument('--target', type=int, required=True)
    parser.add_argument('--replay-json', type=Path, required=True)
    parser.add_argument('--pool', type=Path, required=True)
    parser.add_argument('--selected-station', type=Path, required=True)
    parser.add_argument('--collision-map', type=Path, required=True)
    parser.add_argument('--hand-eye', type=Path, required=True)
    parser.add_argument('--calibration', type=Path, required=True)
    parser.add_argument('--batch', type=int, choices=(1, 2), required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()

    replay_data = json.loads(args.replay_json.read_text())
    if hashlib.sha256(args.collision_map.read_bytes()).hexdigest() != replay_data['scene_collision_map_sha256']:
        raise RuntimeError('collision map fingerprint differs from the original replay')
    rows = [row for row in replay_data['results']
            if row['marker_id'] == args.target and row['degradation_stage'] == 0
            and row['rank'] in (1, 2) and row['strategy'] in ('G', 'B-old')]
    rows.sort(key=lambda row: (row['strategy'], row['rank']))
    expected = {(strategy, rank) for strategy in ('G', 'B-old') for rank in (1, 2)}
    if {(row['strategy'], row['rank']) for row in rows} != expected:
        raise RuntimeError(f'missing decision candidates for target {args.target}')
    ids = {row['candidate_id'] for row in rows}
    candidates = load_candidates(args.pool, ids)
    station_data = json.loads(args.selected_station.read_text())
    hand_eye = np.asarray(json.loads(args.hand_eye.read_text())['Link6_from_camera_optical'])
    calibration = json.loads(args.calibration.read_text())
    intrinsics = np.asarray(calibration['K'], dtype=float)
    import cv2
    depth = cv2.imread(str(args.calibration.with_name(args.calibration.stem + '_depth.png')),
                       cv2.IMREAD_UNCHANGED)
    if depth is None:
        raise RuntimeError('calibration depth image is missing')
    image_shape = depth.shape[:2]
    collision_map = json.loads(args.collision_map.read_text())
    home = np.asarray(station_data['station_home'], dtype=float)
    from mobile_geometry import CollisionMap
    visibility_world = CollisionMap(collision_map['boxes'], .15)

    order = ([('G', 1), ('B-old', 1), ('B-old', 2), ('G', 2)] if args.batch == 1
             else [('B-old', 2), ('G', 2), ('G', 1), ('B-old', 1)])
    row_index = {(row['strategy'], row['rank']): row for row in rows}
    args.output_dir.mkdir(parents=True, exist_ok=False)
    output = args.output_dir/f'{args.case}-target{args.target}-batch{args.batch}.jsonl'
    rclpy.init()
    replay = Replay()
    records = []
    try:
        for order_index, (strategy, rank) in enumerate(order, 1):
            source = row_index[(strategy, rank)]
            candidate = candidates[source['candidate_id']]
            replay.set_scene(collision_map, candidate['station_pose'], candidate['base_height_m'])
            result = evaluate(replay, candidate, np.asarray(source['seed'], dtype=float),
                              np.asarray(candidate['marker_world']), hand_eye, intrinsics,
                              image_shape, home, visibility_world)
            scene_context = dict(
                collision_map_sha256=replay_data['scene_collision_map_sha256'],
                station_pose=[round(float(value), 9) for value in candidate['station_pose']],
                base_height_m=float(candidate['base_height_m']),
                robot_model_sha256=replay.model_sha256)
            scene_fingerprint = hashlib.sha256(json.dumps(
                scene_context, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
            request_input = dict(
                group='rm_group', ik_link='Link6', pose_frame='base_link', constraints=[],
                seed_joint_names=NAMES, target_tcp=candidate['tcp_target_pose'],
                seed=source['seed'], timeout_s=.05, avoid_collisions=True,
                planning_scene_sync_applied=True, planning_scene_fingerprint=scene_fingerprint)
            request_fingerprint = hashlib.sha256(json.dumps(
                request_input, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
            record = dict(case=args.case, target_id=args.target, batch=args.batch,
                          order=order_index, strategy=strategy, rank=rank,
                          candidate_id=source['candidate_id'], request_fingerprint=request_fingerprint,
                          request_input=request_input, scene_context=scene_context,
                          station_pose=candidate['station_pose'],
                          base_height_m=candidate['base_height_m'], robot_model_sha256=replay.model_sha256,
                          degradation_stage=0, camera_roll_deg=source['camera_roll_deg'],
                          old_map_hit=source['old_map_hit'], seed=source['seed'],
                          tcp_target_pose=candidate['tcp_target_pose'],
                          collision_map_sha256=replay_data['scene_collision_map_sha256'],
                          result=result, planning_counters=dict(replay.stats))
            with output.open('a') as stream:
                stream.write(json.dumps(record, ensure_ascii=False)+'\n')
            records.append(record)
        summary = dict(case=args.case, target_id=args.target, batch=args.batch,
                       order=order, output=str(output), records=records,
                       cache_enabled=False, fixed_seed=True, timeout_s=.05,
                       avoid_collisions=True, collision_map_sha256=replay_data['scene_collision_map_sha256'],
                       robot_model_sha256=replay.model_sha256,
                       planning_counters=replay.stats)
        (args.output_dir/f'{args.case}-target{args.target}-batch{args.batch}.json').write_text(
            json.dumps(summary, ensure_ascii=False, indent=2)+'\n')
    finally:
        replay.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
