#!/usr/bin/env python3
"""Gazebo 单站位巡检：原点识别、站位验证、底盘到站、D455 复测和逐点拍照。"""
import argparse
import gzip
import hashlib
from collections import Counter
import json
import random
from pathlib import Path
import time
import subprocess
from collections import deque

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.time import Time
from shape_msgs.msg import SolidPrimitive
from tf2_ros import TransformBroadcaster
from trajectory_msgs.msg import JointTrajectoryPoint

from seed_batches import seed_batches
from recorded_depth import add_depth_recording_argument, finish_depth_recording
from mobile_geometry import CollisionMap, FOOTPRINT, angle, base_tf, forward_hits, inverse_xy, path_cost, rot
from run_inspection import Inspection, LIMITS, NAMES, ROOT, candidate_tiers, errors, matrix, plain, pose
from inspection_pkg.viewpoints import CAMERA_ROLL_DEG, rolled_camera_pose


BASE_NAMES = ['inspection_base_x', 'inspection_base_y', 'inspection_base_yaw', 'inspection_base_z']
BASE_HEIGHT_OFFSET = 0.10
BASE_HEIGHT_MIN = 0.30
BASE_HEIGHT_MAX = 0.50
BASE_HEIGHT_STEP = 0.05
# 站位到目标中心沿平均法线的间距范围，兼顾机械臂前伸与视点可达性。
STATION_GAP_MIN = 0.60
STATION_GAP_MAX = 1.00
# 底盘中心与任一标记保持水平安全间距，避免目标落入底盘占地。
TARGET_KEEPOUT_MIN = 0.50


def transport_spheres(model, joints):
    frames = model.frames(joints)
    for name, owner, origin in zip(model.collision_links, model.collision_owners, model.collision_origins):
        geometry = model.xml.find(f"link[@name='{name}']/collision/geometry")
        box = geometry.find('box')
        if box is not None:
            center = np.zeros(3)
            radius = np.linalg.norm(np.fromstring(box.get('size'), sep=' '))/2
        else:
            mesh = geometry.find('mesh')
            path = model.urdf.parent.parent / mesh.get('filename').split('package://rm_description/')[1]
            dtype = np.dtype([('normal', '<f4', 3), ('v', '<f4', (3, 3)), ('attr', '<u2')])
            vertices = np.fromfile(path, dtype=dtype, offset=84)['v'].reshape(-1, 3)
            vertices = vertices * np.fromstring(mesh.get('scale', '1 1 1'), sep=' ')
            center = (vertices.min(axis=0)+vertices.max(axis=0))/2
            radius = np.linalg.norm(vertices-center, axis=1).max()
        yield ((frames[owner] @ origin @ np.r_[center, 1.])[:3], float(radius))


def pool_open(path):
    opener = gzip.open if str(path).endswith('.gz') else open
    return opener(path, 'rt', encoding='utf-8')


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1024*1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def pool_header(path):
    """读取首个大数组之前的元数据，兼容原始未压缩记录。"""
    with pool_open(path) as stream:
        header = []
        for line in stream:
            if line.lstrip().startswith('"generation_events"'):
                return json.loads(''.join(header).rstrip().rstrip(',') + '}')
            header.append(line)
    raise ValueError('冻结池缺少 generation_events')


def iter_json_array(path, key):
    """逐对象读取 JSON 数组，避免把大型冻结池整体载入内存。"""
    decoder = json.JSONDecoder()
    with pool_open(path) as stream:
        prefix = f'"{key}": ['
        for line in stream:
            if prefix in line:
                buffer = line.split('[', 1)[1]
                break
        else:
            raise ValueError(f'JSON 中未找到数组：{key}')

        offset = 0
        while True:
            while offset < len(buffer) and buffer[offset] in ' \t\n\r,':
                offset += 1
            if offset < len(buffer) and buffer[offset] == ']':
                return
            if offset == len(buffer):
                buffer = stream.read(1024 * 1024)
                offset = 0
                if not buffer:
                    raise ValueError(f'JSON 数组未闭合：{key}')
                continue
            try:
                value, end = decoder.raw_decode(buffer, offset)
            except json.JSONDecodeError:
                chunk = stream.read(1024 * 1024)
                if not chunk:
                    raise
                buffer = buffer[offset:] + chunk
                offset = 0
                continue
            yield value
            offset = end


def candidate_sort_key(candidate, map_name=None):
    geometry_score = float(candidate['geometry_score'])
    candidate_id = candidate['candidate_id']
    if map_name is None:
        return geometry_score, candidate_id
    return not bool(candidate[f'{map_name}_hit']), geometry_score, candidate_id


def select_fixed_pool_candidates(pool_path, station, top_k, target_id=None):
    """同一冻结池下为排序/Seed 消融选固定 K，map miss 不删除候选。"""
    strategies = {
        'G': None, 'B-old': 'old_map', 'B-new': 'new_map',
        'S-old': None, 'S-new': None,
        'BS-old': 'old_map', 'BS-new': 'new_map',
    }
    selected = {name: {} for name in strategies}
    counts = Counter()
    seen = set()
    for candidate in iter_json_array(pool_path, 'candidates'):
        if candidate.get('stage') != 'station_view' or int(candidate['station']) != station:
            continue
        if target_id is not None and int(candidate['marker_id']) != target_id:
            continue
        if str(candidate.get('candidate_status', '')).startswith('rejected:'):
            continue
        candidate_id = candidate['candidate_id']
        if candidate_id in seen:
            continue
        seen.add(candidate_id)
        group = (int(candidate['marker_id']), int(candidate['degradation_stage']))
        counts[group] += 1
        for strategy, map_name in strategies.items():
            rows = selected[strategy].setdefault(group, [])
            rows.append(candidate)
            # S 只替换 Seed，候选顺序和 G 完全一致。
            order_map = None if strategy in ('S-old', 'S-new') else map_name
            rows.sort(key=lambda row: candidate_sort_key(row, order_map))
            del rows[top_k:]
    return selected, dict(candidate_count=sum(counts.values()),
                          candidate_groups={f'{marker}:{stage}': count
                                            for (marker, stage), count in sorted(counts.items())})


class MobileInspection(Inspection):
    def __init__(self, args):
        self.base = None
        self.base_stamp = None
        self.base_samples = []
        self.arm_samples = []
        self.log_base = False
        self.log_arm = False
        self.report = dict(success=False, expected=args.count, origin_ids=[], photos=[], base_arrived=False)
        self.reasons = Counter()
        super().__init__(args)
        self.mode = 'map_mobile'
        self.optimization = json.loads(args.optimization_config.read_text())
        self.staged_ik = bool(self.optimization.get('staged_ik', False))
        if self.staged_ik and (not args.multi_station or self.optimization.get('seed_pool', {}).get('enabled')
                               or self.optimization.get('cross_roll_selection', {}).get('enabled')
                               or self.optimization.get('roll_select_mode') != 'full'):
            raise ValueError('staged_ik requires the full multistation baseline seed/view policy')
        self.flow_optimization = self.optimization.get('flow_optimization', {})
        self.report['flow_optimization'] = dict(self.flow_optimization)
        self.report['origin_scan_metrics'] = dict(planning_calls=0, execution_calls=0, samples=[])
        self.report['arrival_target_metrics'] = {}
        self.capture_candidate_pool = bool(args.capture_candidate_pool)
        self.candidate_pool = {}
        self.candidate_generation = []
        self.candidate_generation_keys = set()
        self.candidate_map_reductions = {}
        if self.capture_candidate_pool:
            self.load_candidate_pool_maps()
        seed_config = self.optimization.get('seed_pool', {})
        self.map_seed_cache = {} if seed_config.get('cache_map_seeds', False) else None
        self.ik_records = []
        self.ik_solution_cache = {}
        self.stats['ik_candidates'] = 0
        self.stats['ik_calls_by_stage'] = {}
        self.stats['ik_ms_by_stage'] = {}
        self.stats['planned_views'] = {}
        self.stats['station_gap_m'] = None
        self.stats['minimum_target_distance_m'] = {}
        self.stats['base_facing_offset_deg'] = None
        self.world_tf = TransformBroadcaster(self.node)
        self.base_client = self.execute.__class__(self.node, FollowJointTrajectory,
            '/inspection_base_controller/follow_joint_trajectory')
        self.collision_map_sha256 = file_sha256(args.collision_map)
        survey = json.loads(args.collision_map.read_text())
        if survey['frame'] != 'world':
            raise ValueError('collision map must be in world')
        self.world = CollisionMap(survey['boxes'], .15, list(transport_spheres(self.model, self.home)))
        self.height_candidates = np.arange(BASE_HEIGHT_MIN, BASE_HEIGHT_MAX + 1e-9,
                                           BASE_HEIGHT_STEP)
        self.station = 0
        self.origin_group_best = None
        # 保留桥接/DDS稍有延迟时仍可与新鲜图像时间戳匹配的关节样本。
        self.js = deque(maxlen=5000)

    def write(self, name, value):
        (self.out/name).write_text(json.dumps(value, default=plain, indent=2)+'\n')

    def load_candidate_pool_maps(self):
        """只为离线候选池标注旧/新图 hit；不改变在线规划使用的地图。"""
        from maps import CheckedRM4D
        from model import digest

        paths = {
            'old_map': self.args.candidate_old_map,
            'new_map': self.args.candidate_new_map,
        }
        for name, path in paths.items():
            manifest = json.loads((path/'manifest.json').read_text())
            if manifest['config'] != {key: value for key, value in self.map_config.items()
                                      if key != 'samples'}:
                raise RuntimeError(f'{name} candidate map uses a different configuration')
            verified = {source: (ROOT/source).is_file() and digest(ROOT/source) == expected
                        for source, expected in manifest['model']['source_hashes'].items()}
            if not all(verified.values()):
                raise RuntimeError(f'{name} candidate map model input hashes do not match')
            reduction = CheckedRM4D(self.map_config)
            with np.load(path/'rm4d.npz', allow_pickle=False) as index:
                if str(index['fingerprint']) != manifest['fingerprint']:
                    raise RuntimeError(f'{name} candidate map index fingerprint mismatch')
                keys = index['keys']
                if len(keys):
                    reduction.map[tuple(keys.T)] = True
            self.candidate_map_reductions[name] = reduction
        self.candidate_map_provenance = {
            name: dict(path=str(path.resolve()),
                       manifest_sha256=hashlib.sha256((path/'manifest.json').read_bytes()).hexdigest(),
                       index_sha256=hashlib.sha256((path/'rm4d.npz').read_bytes()).hexdigest())
            for name, path in paths.items()}

    def capture_candidate(self, candidate):
        """冻结一次实际生成的视点候选；缓存命中只作排序线索，不作可达结论。"""
        stable_fields = dict(
            stage=candidate['stage'], tier=int(candidate['tier']),
            marker_id=int(candidate['marker_id']),
            station_pose=np.round(candidate['station_pose'], 6).tolist(),
            base_height_m=round(float(candidate['base_height_m']), 6),
            degradation_stage=int(candidate['degradation_stage']),
            camera_roll_deg=round(float(candidate['camera_roll_deg']), 6),
            camera_world=np.round(candidate['camera_world'], 6).tolist(),
            tcp_target_pose=np.round(candidate['tcp_target_pose'], 6).tolist(),
        )
        canonical = json.dumps(stable_fields, sort_keys=True, separators=(',', ':'))
        candidate_id = hashlib.sha256(canonical.encode()).hexdigest()[:20]
        frozen = dict(candidate_id=candidate_id, **candidate)
        for name, reduction in self.candidate_map_reductions.items():
            target = np.asarray(candidate['tcp_target_pose'], dtype=float)
            try:
                key = reduction.get_indices_for_ee_pose(target)
                frozen[f'{name}_hit'] = bool(reduction.map[key])
            except IndexError:
                frozen[f'{name}_hit'] = False
        # 同一阶段重复生成的相同候选按 ID 去重。
        self.candidate_pool.setdefault(candidate_id, frozen)
        return candidate_id

    def capture_generation_event(self, event, stable_key):
        """重复站位搜索可能复用同一批观测；只保存一次相同的生成输入。"""
        key = json.dumps(stable_key, sort_keys=True, separators=(',', ':'))
        if key in self.candidate_generation_keys:
            return
        self.candidate_generation_keys.add(key)
        self.candidate_generation.append(event)

    def reject(self, stage, reason, **details):
        self.reasons[stage + ':' + reason] += 1
        with (self.out/'rejections.jsonl').open('a') as stream:
            stream.write(json.dumps(dict(stage=stage, reason=reason, **details), default=plain)+'\n')

    @staticmethod
    def roll_group_samples(views, group_count):
        groups = {}
        for view in views:
            groups.setdefault(int(view['tier']), []).append(view)
        samples = []
        for tier in sorted(groups)[:group_count]:
            samples.extend(groups[tier])
        return samples

    def on_joints(self, message):
        super().on_joints(message)
        self.js.append(message)
        stamp = message.header.stamp
        stamp_s = stamp.sec + stamp.nanosec*1e-9
        if self.log_arm and all(name in message.name for name in NAMES):
            self.arm_samples.append([stamp_s, *[message.position[message.name.index(name)] for name in NAMES]])
        if not hasattr(self, 'world_tf') or not all(name in message.name for name in BASE_NAMES):
            return
        joints = np.array([message.position[message.name.index(name)] for name in BASE_NAMES])
        self.base = np.r_[joints[:3], BASE_HEIGHT_OFFSET + joints[3]]
        self.base_stamp = stamp_s
        self.base_received_wall = time.monotonic()
        if self.log_base:
            self.base_samples.append([stamp_s, *self.base])
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'world'
        transform.child_frame_id = 'base_link'
        transform.transform.translation.x, transform.transform.translation.y = map(float, self.base[:2])
        transform.transform.translation.z = float(self.base[3])
        transform.transform.rotation.z = float(np.sin(self.base[2]/2))
        transform.transform.rotation.w = float(np.cos(self.base[2]/2))
        self.world_tf.sendTransform(transform)

    def run_trajectory(self, trajectory):
        self.log_arm = True
        try:
            super().run_trajectory(trajectory)
        except RuntimeError:
            expected = self.trajectory_q(trajectory)[-1]
            self.event('arm_execution_evidence', expected=expected, measured=self.q(), error=self.q()-expected)
            raise
        finally:
            self.log_arm = False

    def sync_scene(self, site, height=None):
        height = float(self.base[3] if height is None and self.base is not None else height or .15)
        btw = np.linalg.inv(base_tf(site, height))
        boxes = [(box['name'], btw @ base_tf([center[0], center[1], box['yaw']], center[2]), 2*extent)
                 for box, center, extent, _ in self.world.boxes]
        boxes.append(('ground', btw @ base_tf([0., 0., 0.], -.05), [18., 18., .10]))
        # The physical chassis is a fixed 0.10 m box; the inspection_base_z
        # joint lifts the arm deck above it.
        chassis = np.eye(4)
        chassis[2, 3] = .05 - height
        boxes.append(('chassis', chassis, [*FOOTPRINT, .10]))
        objects = []
        for name, transform, size in boxes:
            obj = CollisionObject(id='mobile_'+name, operation=CollisionObject.ADD)
            obj.header.frame_id = 'base_link'
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(map(float, size)))]
            obj.primitive_poses = [pose(transform)]
            objects.append(obj)
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = objects
        if not self.call(self.clients['scene'], ApplyPlanningScene.Request(scene=scene)).success:
            raise RuntimeError('planning_scene_sync_failed')

    def observation(self, *, survey=False, wait_timeout=10.):
        found, frame = self.observe(survey=survey, wait_timeout=wait_timeout)
        stamp = Time(nanoseconds=round(frame['stamp_s']*1e9))
        self.until(lambda: self.tf.can_transform('world', 'base_link', stamp), 3)
        wtb = matrix(self.tf.lookup_transform('world', 'base_link', stamp).transform)
        for obs in found.values():
            obs['marker_world'] = wtb @ obs['T']
            obs['camera_world'] = wtb @ obs['camera']
        frame['world_from_base_at_image'] = wtb
        self.intrinsics, self.shape = frame['K'], frame['depth'].shape
        return found, frame

    def _record_origin(self, found, frame, scan_yaw):
        """保留目标观测，并按同一帧覆盖数量选择共同扫描角。"""
        self.report['origin_scan_metrics'].setdefault('image_samples', []).append(dict(
            yaw_rad=float(frame['q'][0]), stamp_s=float(frame['stamp_s']), ids=sorted(found)))
        if found:
            yaw = float(next(iter(found.values())).get('pnp_link1_yaw_rad', scan_yaw))
            principal = frame['K'][:2, 2]
            centroid = np.mean([obs['uv'] for obs in found.values()], axis=0)
            score = (-len(found), float(np.linalg.norm(centroid - principal)),
                     float(np.mean([obs['reprojection_px'] for obs in found.values()])))
            if self.origin_group_best is None or score < self.origin_group_best['score']:
                self.origin_group_best = dict(score=score, yaw_rad=yaw, ids=sorted(found),
                                              stamp_s=frame['stamp_s'] if frame is not None else None)
                if frame is not None:
                    self.save_frame(self.out/'origin_pnp_best_group', frame)
        for mid, obs in found.items():
            obs['scan_link1_yaw_rad'] = float(obs.get('pnp_link1_yaw_rad', scan_yaw))
            score = (float(obs.get('reprojection_px', 99.)),
                     float(obs.get('center_error_px', 99.)))
            previous = self.known.get(mid)
            previous_score = ((float(previous.get('reprojection_px', 99.)),
                               float(previous.get('center_error_px', 99.)))
                              if previous else None)
            if previous is None or score < previous_score:
                self.known[mid] = obs
                if frame is not None:
                    self.save_frame(self.out/f'origin_pnp_best_id{mid}', frame, obs)

    def dynamic_link1_scan(self, target):
        """在 Link1 旋转执行期间低频采样 RGB-D/PnP，不把离线照片当成输入。"""
        current = self.q()
        if np.max(np.abs(current-target)) < .005:
            self.spin(.2)
            found, frame = self.observation(survey=True)
            self._record_origin(found, frame, float(current[0]))
            return found, frame
        planning_started = time.monotonic()
        original_speed_percent = self.args.speed_percent
        if self.flow_optimization.get('link1_scan', False):
            scan_speed_percent = int(self.flow_optimization.get(
                'link1_scan_speed_percent', original_speed_percent))
            if not 1 <= scan_speed_percent <= 100:
                raise RuntimeError('invalid_link1_scan_speed_percent')
            self.args.speed_percent = scan_speed_percent
        try:
            trajectory = self.plan(current, self.joints_goal(target), .55)
        finally:
            self.args.speed_percent = original_speed_percent
        scan_metrics = self.report['origin_scan_metrics']
        scan_metrics['planning_calls'] += 1
        scan_metrics['planning_wall_s'] = scan_metrics.get('planning_wall_s', 0.) + (time.monotonic()-planning_started)
        if trajectory is None or not self.audit(np.vstack([current, self.trajectory_q(trajectory)])):
            raise RuntimeError('dynamic_link1_scan_planning_failed')
        scan_path = self.trajectory_q(trajectory)
        if self.flow_optimization.get('link1_scan', False):
            yaw_steps = np.diff(scan_path[:, 0])
            if np.any(yaw_steps < -1e-4):
                raise RuntimeError('link1_scan_trajectory_not_monotonic')
        goal = ExecuteTrajectory.Goal(trajectory=trajectory)
        future = self.execute.send_goal_async(goal)
        self.until(future.done, 5)
        handle = future.result()
        if not handle.accepted:
            raise RuntimeError('dynamic_link1_scan_rejected')
        result = handle.get_result_async()
        scan_metrics['execution_calls'] += 1
        scan_started = time.monotonic()
        best = {}
        last_frame = None
        next_sample = time.monotonic()
        deadline = next_sample + 45.
        self.log_arm = True
        try:
            while not result.done():
                if time.monotonic() >= deadline:
                    handle.cancel_goal_async()
                    self.spin(.5)
                    raise RuntimeError('dynamic_link1_scan_timeout')
                self.spin(.03)
                if time.monotonic() < next_sample:
                    continue
                next_sample = time.monotonic() + .20
                try:
                    found, frame = self.observation(survey=True, wait_timeout=.18)
                except RuntimeError:
                    continue
                last_frame = frame
                sampled_q = self.q()
                sample_record = dict(stamp_s=float(frame['stamp_s']), elapsed_wall_s=time.monotonic()-scan_started,
                                    link1_yaw_rad=float(sampled_q[0]), ids=sorted(found))
                scan_metrics['samples'].append(sample_record)
                self._record_origin(found, frame, float(sampled_q[0]))
                for mid, obs in found.items():
                    score = (float(obs.get('reprojection_px', 99.)),
                             float(obs.get('center_error_px', 99.)))
                    if mid not in best or score < best[mid][0]:
                        best[mid] = (score, obs, frame)
        finally:
            self.log_arm = False
        if result.result().result.error_code.val != 1:
            raise RuntimeError('dynamic_link1_scan_execution_failed')
        self.arrival(self.trajectory_q(trajectory)[-1])
        scan_metrics['execution_wall_s'] = scan_metrics.get('execution_wall_s', 0.) + (time.monotonic()-scan_started)
        return {mid: item[1] for mid, item in best.items()}, last_frame

    def recover_origin(self, record, samples):
        # 只在已看见标识的角度附近填一个实际图像采样间隙。
        by_yaw = sorted(samples, key=lambda sample: sample['yaw_rad'])
        gaps = []
        for left, right in zip(by_yaw, by_yaw[1:]):
            gap = right['yaw_rad'] - left['yaw_rad']
            if not .015 <= gap <= .30 or not (left['ids'] or right['ids']):
                continue
            gaps.append((gap, len(set(left['ids']) ^ set(right['ids'])), left, right))
        if not gaps:
            record['outcome'] = 'no_supported_local_gap'
            return
        _, _, left, right = max(gaps, key=lambda entry: entry[:2])
        yaw = (left['yaw_rad'] + right['yaw_rad']) / 2
        target = self.home.copy()
        target[0] = yaw
        tick = time.monotonic()
        role = self.model.limits[0]
        if not (role[0] + .05 <= yaw <= role[1] - .05):
            record['outcome'] = 'joint_limit_margin'
            return
        record.update(attempted=True, yaw_rad=yaw, supporting_samples=[left, right],
                      time_budget_s=32., max_local_offset_rad=.15)
        self.recovery_deadline = tick + record['time_budget_s']
        try:
            start = self.q()
            if np.max(np.abs(start - target)) >= .005:
                trajectory = self.plan(start, self.joints_goal(target), .55)
                if trajectory is None:
                    record['outcome'] = 'no_path'
                    return
                self.run_trajectory(trajectory)
            self.spin(.25)
            # 同一个停稳点最多取三帧；由常规群体 PnP 规则统一汇总。
            for index in range(1, 4):
                found, frame = self.observation(survey=True, wait_timeout=1.5)
                self.save_frame(self.out/f'origin_recovery_{index}', frame)
                self._record_origin(found, frame, yaw)
                if len(self.known) == self.args.count:
                    break
            record['outcome'] = 'complete' if len(self.known) == self.args.count else 'incomplete'
        except RuntimeError as exc:
            record['outcome'] = str(exc)
            raise
        finally:
            del self.recovery_deadline
            record['extra_wall_s'] = time.monotonic() - tick
            record['recovered_ids'] = sorted(set(self.known) - set(record['first_scan_ids']))
            self.report['origin_ids'] = scan_ids = sorted(self.known)
            self.report['origin_scan_metrics']['coverage_ids'] = scan_ids

    def scan_origin(self):
        self.transit(self.home)
        self.spin(.25)
        found, frame = self.observation(survey=True)
        self.save_frame(self.out/'homestart', frame)
        self.save_frame(self.out/'home_start', frame)
        self._record_origin(found, frame, 0.)
        
        scan_metrics = self.report['origin_scan_metrics']
        if self.flow_optimization.get('link1_scan', False):
            limits = np.asarray(self.model.limits, dtype=float)
            margin = float(self.flow_optimization.get('link1_limit_margin_rad', .05))
            low, high = float(limits[0, 0] + margin), float(limits[0, 1] - margin)
            if low >= high or not low <= self.home[0] <= high:
                raise RuntimeError('invalid_link1_scan_limits_or_home')
            scan_metrics.update(limit_rad=limits[0].tolist(), safety_margin_rad=margin,
                                start_yaw_rad=low, end_yaw_rad=high, mode='single_planned_sweep',
                                speed_percent=int(self.flow_optimization.get(
                                    'link1_scan_speed_percent', self.args.speed_percent)))
            # 先定位到安全最小角；该移动只作定位，不进入扫描观测数据。
            minimum = self.home.copy()
            minimum[0] = low
            self.transit(minimum)
            scan_metrics['positioning_yaw_rad'] = float(self.q()[0])
            scan_started = time.monotonic()
            maximum = self.home.copy()
            maximum[0] = high
            found, _ = self.dynamic_link1_scan(maximum)
            scan_metrics['scan_wall_s'] = time.monotonic() - scan_started
            scan_metrics['coverage_ids'] = sorted(self.known)
            self.report['origin_ids'] = sorted(self.known)
            self.event('origin_observation', link1_yaw_rad=float(self.q()[0]),
                       ids=sorted(found), total=len(self.known))
        else:
            scan_metrics['mode'] = 'baseline_segmented_scan'
            scan_started = time.monotonic()
            # 基线保留原有双向分段扫描，作为同代码配置对照。
            for yaw in (*np.linspace(self.home[0], -3.06, 13)[1:],
                        *np.linspace(-3.06, 3.06, 25)[1:]):
                joints = self.home.copy()
                joints[0] = yaw
                found, _ = self.dynamic_link1_scan(joints)
                self.report['origin_ids'] = sorted(self.known)
                self.event('origin_observation', link1_yaw_rad=float(self.q()[0]),
                           ids=sorted(found), total=len(self.known))
            scan_metrics['scan_wall_s'] = time.monotonic() - scan_started
            scan_metrics['coverage_ids'] = sorted(self.known)
        recovery_enabled = bool(self.optimization.get('origin_visual_recovery', False))
        recovery = dict(enabled=recovery_enabled, first_scan_ids=sorted(self.known),
                        first_scan_complete=len(self.known) == self.args.count,
                        attempted=False, recovered_ids=[], extra_wall_s=0.)
        scan_metrics['recovery'] = recovery
        if recovery_enabled and len(self.known) < self.args.count:
            self.recover_origin(recovery, scan_metrics['image_samples'])
        if self.args.scan_only:
            if not self.known:
                raise RuntimeError('origin_rgbd_observation_empty')
        elif len(self.known) != self.args.count:
            raise RuntimeError('origin_rgbd_coverage_incomplete')
        if self.origin_group_best is None:
            raise RuntimeError('origin_group_observation_missing')
        self.report['origin_pnp_best_group'] = self.origin_group_best
        self.home[0] = self.origin_group_best['yaw_rad']
        best_yaw = float(self.origin_group_best['yaw_rad'])
        self.transit(self.home)
        scan_metrics['best_group_yaw_rad'] = best_yaw
        scan_metrics['best_group_arrival_yaw_rad'] = float(self.q()[0])
        scan_metrics['best_group_arrival_error_rad'] = float(abs(self.q()[0]-best_yaw))
        scan_metrics['returned_to_best_group'] = scan_metrics['best_group_arrival_error_rad'] < .008
        self.world.spheres = list(transport_spheres(self.model, self.home))
        if self.world.occupied(self.base[:3], self.base[3]):
            raise RuntimeError('origin_group_home_transport_collision')
        self.event('origin_scan_complete', ids=sorted(self.known),
                   group_pnp=self.origin_group_best)

    def view_tiers(self, obs):
        marker = obs['marker_world']
        phases = ((0, (0.,)), (1, (0.,)),
                  (2, (0., 2., 5., 10., 20., 30.)))
        tier_index = 0
        for stage, aims in phases:
            for tier in candidate_tiers(marker[:3, 3], obs['camera_world'][:3, 3], marker[:3, :3],
                    aims=aims, tilts=(0., 10., 20., 30., 45., 60.),
                    rolls=CAMERA_ROLL_DEG, distance_step=.05, distance_n=3, az_step=45):
                for view in tier:
                    view = dict(view, tier=tier_index, degradation_stage=stage, marker_world=marker,
                                degradation_reason=('ideal' if stage == 0 else
                                                     'relaxed_joint_margin' if stage == 1 else
                                                     'optical_axis_offset'))
                    reason = self.world.visible(marker, view['camera'], self.intrinsics, self.shape)
                    if reason:
                        self.reject('view_geometry', reason, id=obs['id'], view=view)
                    else:
                        yield view
                tier_index += 1

    def sites(self, start, view_sets):
        reduction = self.map.reduction
        markers = [obs['marker_world'] for obs in self.known.values()]
        center = np.mean([marker[:2, 3] for marker in markers], axis=0)
        normal = np.mean([marker[:2, 2] for marker in markers], axis=0)
        normal /= np.linalg.norm(normal)
        tangent = rot(np.pi/2) @ normal
        zero_home = self.home.copy()
        zero_home[0] = 0.
        look = (self.model.fk(zero_home) @ self.flange_camera)[:2, 2]
        mounting_yaw = np.arctan2(look[1], look[0])
        sites_xy = {}
        if self.capture_candidate_pool:
            input_snapshot = dict(
                kind='input_snapshot', start_pose=np.asarray(start).tolist(),
                markers={str(mid): np.asarray(obs['marker_world']).tolist()
                         for mid, obs in sorted(self.known.items())},
                views={str(mid): [dict(
                    camera=np.asarray(view['camera']).tolist(),
                    marker_world=np.asarray(view['marker_world']).tolist(),
                    degradation_stage=int(view['degradation_stage']),
                    tier=int(view['tier']), roll_deg=float(view['roll_deg']))
                    for view in views] for mid, views in sorted(view_sets.items())},
                heights=self.height_candidates.tolist(),
                transport_home=self.home.tolist(),
                camera_intrinsics=self.intrinsics.tolist(),
                image_shape=list(self.shape),
                collision_map_sha256=hashlib.sha256(self.args.collision_map.read_bytes()).hexdigest())
            self.capture_generation_event(input_snapshot, input_snapshot)
        for height in self.height_candidates:
            for marker_id, views in view_sets.items():
                for view in self.roll_group_samples(views, 9):
                    flange = view['camera'] @ self.camera_flange
                    active_xy = inverse_xy(reduction, flange, height)
                    for xy in active_xy:
                        sites_xy[tuple(np.round(xy/.05).astype(int))] = (xy, 'rm4d_inverse')
                    if self.capture_candidate_pool:
                        for name, proposal_map in self.candidate_map_reductions.items():
                            proposed = inverse_xy(proposal_map, flange, height)
                            query_event = dict(
                                kind='inverse_query', source=f'{name}_inverse',
                                height_m=float(height), marker_id=int(marker_id),
                                degradation_stage=int(view['degradation_stage']),
                                tier=int(view['tier']), roll_deg=float(view['roll_deg']),
                                camera_world=np.asarray(view['camera']).tolist(),
                                flange_world=np.asarray(flange).tolist(),
                                raw_xy_count=int(len(proposed)),
                                raw_xy=[np.asarray(xy).tolist() for xy in proposed])
                            self.capture_generation_event(query_event, dict(
                                kind=query_event['kind'], source=query_event['source'],
                                height_m=round(float(height), 6), marker_id=int(marker_id),
                                degradation_stage=int(view['degradation_stage']),
                                tier=int(view['tier']), roll_deg=round(float(view['roll_deg']), 6),
                                camera_world=np.round(view['camera'], 6).tolist()))
        for offset in (-.24, -.12, 0., .12, .24):
            for gap in (.70, .78, .86, .94, 1.00):
                xy = center + gap*normal + offset*tangent
                sites_xy.setdefault(tuple(np.round(xy/.05).astype(int)), (xy, 'geometric_fallback'))
                if self.capture_candidate_pool:
                    geometric_event = dict(
                        kind='geometric_query', source='geometric_fallback',
                        center_xy=center.tolist(), normal_xy=normal.tolist(),
                        tangent_xy=tangent.tolist(), gap_m=float(gap),
                        tangent_offset_m=float(offset), raw_xy=xy.tolist(),
                        quantized_xy_key=np.round(xy/.05).astype(int).tolist())
                    self.capture_generation_event(geometric_event, geometric_event)
        sites = self.filter_station_xy(sites_xy, start, markers, center, normal, tangent,
                                       zero_home, mounting_yaw)
        if not sites:
            return []
        return self.rank_sites(sites, start, view_sets, reduction, center, normal, markers)

    def filter_station_xy(self, sites_xy, start, markers, center, normal, tangent,
                          zero_home, mounting_yaw):
        sites = []
        for xy, source in sites_xy.values():
            gap = (xy-center) @ normal
            min_target_distance = min(float(np.linalg.norm(xy-marker[:2, 3])) for marker in markers)
            if min_target_distance < TARGET_KEEPOUT_MIN:
                self.reject('station', 'target_keepout_0.5m', xy=xy, source=source,
                            minimum_target_distance_m=min_target_distance)
                continue
            if not STATION_GAP_MIN <= gap <= STATION_GAP_MAX or abs((xy-center) @ tangent) > .43:
                self.reject('station', 'outside_observed_standoff_window', xy=xy, source=source)
                continue
            face = np.arctan2(*(center - xy)[::-1])
            for offset in (0., -90., 90., 180.):
                site = np.r_[xy, angle(face+np.deg2rad(offset))]
                station_home = zero_home.copy()
                station_home[0] = angle(-np.deg2rad(offset) - mounting_yaw)
                if np.any(np.abs(station_home) > LIMITS):
                    self.reject('station', 'home_joint_limit', site=site, source=source,
                                station_home=station_home)
                    continue
                reason = self.world.occupied(site, float(start[3]))
                if reason:
                    self.reject('station', reason, site=site, source=source)
                    continue
                sites.append((site, source, station_home, offset))
        return sites

    def rank_sites(self, sites, start, view_sets, reduction, center, normal, markers):
        quality = np.zeros(len(sites))
        unsupported = np.zeros(len(sites), dtype=int)
        reach_quality = np.zeros(len(sites))
        height_hint = np.full(len(sites), float(start[3]))
        for index, (site, _, _, _) in enumerate(sites):
            best = None
            for height in self.height_candidates:
                inverse_site = np.linalg.inv(base_tf(site, height))
                missing = 0
                penalty = 0.
                reach = 0.
                for views in view_sets.values():
                    sample = self.roll_group_samples(views, 45)
                    flanges = np.array([view['camera'] @ self.camera_flange for view in sample])
                    hits = forward_hits(reduction, inverse_site @ flanges)
                    missing += int(not hits.any())
                    hit_tiers = np.where(hits, np.array([view['tier'] for view in sample]), 30)
                    best_index = int(np.argmin(hit_tiers))
                    penalty += float(hit_tiers[best_index])
                    if hits.any():
                        flange = inverse_site @ flanges[best_index]
                        reach += float(np.linalg.norm(flange[:2, 3]))
                score = (missing, penalty, abs(height-start[3]))
                if best is None or score < best[0]:
                    best = (score, height, missing, penalty, reach)
            quality[index] = best[3]
            unsupported[index] = best[2]
            height_hint[index] = best[1]
            reach_quality[index] = best[4]
        ranked = []
        for (site, source, home, offset), missing, penalty, reach, hint in zip(
                sites, unsupported, quality, reach_quality, height_hint):
            cost = path_cost(np.array([start[:3], site]))
            base_cost = (cost['xy_m'] + .15*cost['yaw_rad'] + .50*cost['height_m'])
            arm_cost = (penalty, round(reach / .05))
            ranked.append(dict(pose=site, source=source, map_unknown_targets=missing,
                               map_tier_penalty=penalty, map_flange_reach_m=reach,
                               height_hint_m=hint, lower_cost=[missing, *arm_cost, base_cost],
                               station_gap_m=float((site[:2]-center) @ normal),
                               minimum_target_distance_m=float(min(np.linalg.norm(
                                   site[:2]-marker[:2, 3]) for marker in markers)),
                               station_home=home, base_facing_offset_deg=offset))
        # 先保证覆盖，再减少视点降级和法兰前伸，底盘行程仅作同级取舍。
        return sorted(ranked, key=lambda item: tuple(item['lower_cost']))

    def choose_view(self, mid, views, site, current, *, stage, current_height=None,
                    fixed_height=False, home=None, station_source='unknown'):
        home = self.home if home is None else home
        current_height = float(self.base[3] if current_height is None else current_height)
        deferred_rolls = {}
        roll_seeds = {}
        cross_roll = self.optimization.get('cross_roll_selection', {})
        cross_roll_enabled = bool(cross_roll.get('enabled', False))
        pending_roll_solutions = []
        pending_tier = None
        primary_roll_counts = {}
        rolls_seen_by_tier = {}

        def select_ranked_roll_solution(candidates):
            for candidate in sorted(candidates, key=lambda item: item[0]):
                (total_cost, joints, camera, flange, roll, margin, dq, cost,
                 candidate_view, candidate_id, site_height) = candidate
                outbound = self.plan(current, self.joints_goal(joints), .55)
                if outbound is None or not self.audit(np.vstack([current, self.trajectory_q(outbound)])):
                    self.reject(stage, 'no_valid_arm_outbound_path', q=joints,
                                station=self.station, id=mid, view=candidate_view,
                                base_height_m=site_height)
                    path_valid = False
                else:
                    inbound = self.plan(joints, self.joints_goal(home), .55)
                    path_valid = (inbound is not None and
                                  self.audit(np.vstack([joints, self.trajectory_q(inbound)])))
                    if not path_valid:
                        self.reject(stage, 'no_valid_arm_home_path', q=joints,
                                    station=self.station, id=mid, view=candidate_view,
                                    base_height_m=site_height)
                for record in self.ik_records:
                    if (record.get('view_candidate_id') == candidate_id and
                            record.get('solution') is not None and
                            np.allclose(record['solution'], joints)):
                        record['path_valid'] = path_valid
                        record['cost'] = dict(cost, total=total_cost)
                if not path_valid:
                    continue
                for record in self.ik_records:
                    if (record.get('view_candidate_id') == candidate_id and
                            record.get('solution') is not None and
                            np.allclose(record['solution'], joints)):
                        record['selected'] = True
                camera_world = base_tf(site, site_height) @ camera
                for deferred_view, deferred_hit in deferred_rolls.get(
                        int(candidate_view['tier']), []):
                    self.reject(stage, 'roll_top_k_pruned_after_success', id=mid,
                                tier=int(candidate_view['tier']),
                                camera_roll_deg=float(deferred_view['roll_deg']),
                                rm4d_hit=deferred_hit,
                                retained_top_k=int(self.optimization.get('roll_top_k', 2)))
                data = dict(candidate_view, q=joints, camera_world=camera_world,
                            camera_base=camera, flange_base=flange,
                            base_height_m=site_height, joint_margin=margin,
                            camera_roll_deg=float(roll),
                            camera_roll_mode='optical_axis_local', joint_delta_rad=dq,
                            arm_outbound=self.trajectory_q(outbound),
                            arm_home=self.trajectory_q(inbound))
                return data, outbound
            return None, None

        if self.optimization.get('roll_select_mode') == 'pruned':
            grouped_views = {}
            preview_counts = Counter()
            preview_limits = {0: min(self.args.max_views, 20),
                              1: self.args.max_views, 2: self.args.max_views}
            for view in views:
                degradation_stage = int(view['degradation_stage'])
                if preview_counts[degradation_stage] >= preview_limits.get(
                        degradation_stage, self.args.max_views):
                    continue
                preview_counts[degradation_stage] += 1
                grouped_views.setdefault(int(view['tier']), []).append(view)
            retained = []
            top_k = max(1, int(self.optimization.get('roll_top_k', 2)))
            current_flange = self.fk(current)
            seed_config = self.optimization.get('seed_pool', {})
            score_weights = np.asarray(seed_config.get('joint_weights', np.ones(6)), dtype=float)
            margin_weight = float(seed_config.get('margin_weight', .2))
            for tier, tier_views in grouped_views.items():
                ranked_rolls = []
                for view in tier_views:
                    best_score = None
                    map_hit = False
                    for height in self.height_candidates:
                        tcp_target = (np.linalg.inv(base_tf(site, height)) @ view['camera'] @
                                      self.camera_flange)
                        hits_before_query = self.stats['map_hits']
                        candidate_seeds = self.seeds(
                            tcp_target, current, count=seed_config.get('rm4d_top_k', 2))
                        hit = self.stats['map_hits'] > hits_before_query
                        rm4d_seeds = candidate_seeds[:-2]
                        seed_score = (min(self.seed_score(seed, current, score_weights, margin_weight)
                                          for seed in rm4d_seeds) if rm4d_seeds else float('inf'))
                        position_error = np.linalg.norm(tcp_target[:3, 3] - current_flange[:3, 3])
                        angle_error = errors(current_flange, tcp_target)[1]
                        score = (not bool(rm4d_seeds), seed_score,
                                 not hit, position_error + .15 * angle_error)
                        if best_score is None or score < best_score:
                            best_score = score
                            map_hit = hit
                    ranked_rolls.append((best_score, view, map_hit))
                ranked_rolls.sort(key=lambda item: item[0])
                primary_roll_counts[int(tier)] = min(top_k, len(ranked_rolls))
                retained.extend(item[1] for item in ranked_rolls)
                deferred_rolls[int(tier)] = [
                    (item[1], item[2]) for item in ranked_rolls[top_k:]]
            views = retained
        stage_counts = Counter()
        stage_started = {}
        stage_view_limit = {0: min(self.args.max_views, 20), 1: self.args.max_views,
                            2: self.args.max_views}
        stage_time_limit = {0: min(self.args.view_budget, 3.0),
                            1: self.args.view_budget, 2: self.args.view_budget}
        frozen_candidates = {}
        if self.capture_candidate_pool:
            current_flange = self.fk(current)
            pool_order = 0
            candidate_heights = ([current_height] if fixed_height else self.height_candidates)
            for candidate_view in views:
                for height in candidate_heights:
                    pool_order += 1
                    site_height = float(height)
                    inverse_base = np.linalg.inv(base_tf(site, site_height))
                    camera_goal = inverse_base @ candidate_view['camera']
                    target = camera_goal @ self.camera_flange
                    position_error = float(np.linalg.norm(target[:3, 3]-current_flange[:3, 3]))
                    orientation_error = float(errors(current_flange, target)[1])
                    pool_id = self.capture_candidate(dict(
                        marker_id=int(mid), stage=stage, station=int(self.station),
                        station_source=station_source, station_pose=np.asarray(site).tolist(),
                        base_height_m=site_height,
                        degradation_stage=int(candidate_view['degradation_stage']),
                        tier=int(candidate_view['tier']),
                        camera_roll_deg=float(candidate_view['roll_deg']),
                        camera_world=np.asarray(candidate_view['camera']).tolist(),
                        marker_world=np.asarray(candidate_view['marker_world']).tolist(),
                        tcp_target_pose=np.asarray(target).tolist(),
                        geometry_position_error_m=position_error,
                        geometry_orientation_error_rad=orientation_error,
                        geometry_score=position_error + .15*orientation_error,
                        generation_order=pool_order,
                        candidate_status='generated_not_tested'))
                    frozen_candidates[(id(candidate_view), site_height)] = pool_id
        for view in views:
            view_tier = int(view['tier'])
            roll_index = rolls_seen_by_tier.get(view_tier, 0)
            rolls_seen_by_tier[view_tier] = roll_index + 1
            tier_changed = pending_tier is not None and view_tier != pending_tier
            reached_pruned_fallback = (
                cross_roll_enabled and self.optimization.get('roll_select_mode') == 'pruned' and
                pending_tier == view_tier and
                roll_index == primary_roll_counts.get(view_tier, 0))
            if cross_roll_enabled and (tier_changed or reached_pruned_fallback):
                selected, trajectory = select_ranked_roll_solution(pending_roll_solutions)
                if selected is not None:
                    return selected, trajectory
                pending_roll_solutions = []
            pending_tier = view_tier
            degradation_stage = int(view['degradation_stage'])
            if stage_counts[degradation_stage] >= stage_view_limit.get(degradation_stage, self.args.max_views):
                continue
            stage_started.setdefault(degradation_stage, time.monotonic())
            stage_counts[degradation_stage] += 1
            if time.monotonic()-stage_started[degradation_stage] > stage_time_limit.get(degradation_stage, self.args.view_budget):
                continue
            # Height is optimized inside one viewpoint degradation tier.  The
            # station XY/yaw never changes here.
            heights = ([current_height] if fixed_height else
                       sorted(self.height_candidates, key=lambda h: abs(h-current_height)))
            for height in heights:
                if time.monotonic()-stage_started[degradation_stage] > stage_time_limit.get(degradation_stage, self.args.view_budget):
                    break
                site_height = float(height)
                reason = self.world.occupied(site, site_height)
                details = dict(station=self.station, id=mid, view=view, base_height_m=site_height)
                if reason:
                    self.reject(stage, reason, **details)
                    continue
                self.sync_scene(site, site_height)
                btw = np.linalg.inv(base_tf(site, site_height))
                target = btw @ view['camera'] @ self.camera_flange
                self.stats['candidate_count'] += 1
                candidate_id = f'{stage}:{mid}:{self.stats["candidate_count"]}'
                pool_id = frozen_candidates.get((id(view), site_height))
                camera_goal = btw @ view['camera']
                if np.linalg.norm(camera_goal[:3, 3] - self.model.bound_center) > (
                        self.model.bound_radius + np.linalg.norm(self.flange_camera[:3, 3]) + .001):
                    if pool_id:
                        self.candidate_pool[pool_id]['candidate_status'] = 'rejected:outside_camera_position_sphere'
                    self.reject(stage, 'outside_camera_position_sphere', **details)
                    self.record_ik(dict(
                        view_candidate_id=candidate_id,
                        camera_roll_deg=float(view['roll_deg']),
                        base_height_m=site_height,
                        station=self.station,
                        tcp_target_pose=target,
                        prefilter_result='rejected:outside_camera_position_sphere',
                        prescore=None, rm4d_hit=None, rm4d_seed_count=0, seed_source=None,
                        seed_rank=None, timeout_s=.03, ik_success=False, ik_duration_ms=0.,
                        collision_valid=None, cost={}, path_valid=None, selected=False))
                    continue
                prefilter = self.optimization.get('roll_prefilter', {})
                if prefilter.get('enabled', False):
                    rejection = self.roll_prefilter(target, prefilter, site_height)
                    if rejection:
                        if pool_id:
                            self.candidate_pool[pool_id]['candidate_status'] = 'rejected:' + rejection
                        self.reject(stage, rejection, **details)
                        self.record_ik(dict(
                            view_candidate_id=candidate_id,
                            station=self.station,
                            base_height_m=site_height,
                            camera_roll_deg=float(view['roll_deg']),
                            tcp_target_pose=target,
                            prefilter_result='rejected:' + rejection, prescore=None,
                            rm4d_hit=None, rm4d_seed_count=0, seed_source=None, seed_rank=None,
                            timeout_s=0., ik_success=False, ik_duration_ms=0.,
                            collision_valid=None, cost={}, path_valid=None, selected=False))
                        continue
                if pool_id:
                    self.candidate_pool[pool_id]['candidate_status'] = 'passed_prefilter_entered_ik'
                dq_limit = (2.0, 2.6, 3.0)[degradation_stage]
                margin_limit = (.10, .05, .02)[degradation_stage]
                seed_config = self.optimization.get('seed_pool', {})
                seed_enabled = seed_config.get('enabled', False)
                prescore = None
                hits_before_query = self.stats['map_hits']
                seeds = self.seeds(target, current,
                                   count=seed_config.get('rm4d_top_k', 2)) if seed_enabled else self.seeds(target, current)
                map_hit = self.stats['map_hits'] > hits_before_query
                if seed_enabled:
                    seed_sources = [(seed, 'rm4d') for seed in seeds[:-2]]
                    if seed_config.get('neighbor_roll') and roll_seeds.get(int(view['tier'])):
                        current_roll = float(view['roll_deg'])
                        _, neighbor_seed = min(
                            roll_seeds[int(view['tier'])],
                            key=lambda item: abs((item[0]-current_roll+180.) % 360.-180.))
                        seed_sources.append((neighbor_seed.copy(), 'neighbor_roll'))
                    if seed_config.get('include_current', True):
                        seed_sources.append((current.copy(), 'current'))
                    if seed_config.get('include_zero', True):
                        seed_sources.append((np.zeros(6), 'zero'))
                    priority = seed_config.get('source_priority', [])
                    source_order = {source: index for index, source in enumerate(priority)}
                    seed_sources.sort(key=lambda item: source_order.get(item[1], len(source_order)))
                    dedup_eps = float(seed_config.get('dedup_eps_rad', .05))
                    weights = np.asarray(seed_config.get('joint_weights', np.ones(6)), dtype=float)
                    if weights.shape != (6,) or np.any(weights <= 0):
                        raise ValueError('seed_pool.joint_weights must contain six positive values')
                    unique_sources = []
                    for seed, source in seed_sources:
                        seed = self.normalize_seed(seed, current)
                        if seed is None:
                            continue
                        if any(np.linalg.norm((seed - old_seed) * weights) <= dedup_eps
                               for old_seed, _ in unique_sources):
                            continue
                        unique_sources.append((seed, source))
                    margin_weight = float(seed_config.get('margin_weight', .2))
                    rm4d_scores = [self.seed_score(seed, current, weights, margin_weight)
                                   for seed, source in unique_sources if source == 'rm4d']
                    prescore = min(rm4d_scores) if rm4d_scores else None
                    unique_sources.sort(key=lambda item: (
                        source_order.get(item[1], len(source_order)),
                        self.seed_score(item[0], current, weights, margin_weight)))
                    max_requests = max(1, int(self.optimization.get('max_ik_per_roll', 3)))
                    seed_sources = unique_sources[:max_requests]
                    seed_list = [seed for seed, _ in seed_sources]
                else:
                    seed_sources = [(self.normalize_seed(current, current), 'current')]
                    seed_sources.extend((self.normalize_seed(seed, current), 'rm4d')
                                        for seed in seeds[:-2])
                    seed_sources.append((self.normalize_seed(seeds[-1], current), 'zero'))
                    seed_sources = [(seed, source) for seed, source in seed_sources if seed is not None]
                    seed_list = [seed for seed, _ in seed_sources]
                request_timeout = .03
                if seed_enabled:
                    request_timeout = .03 if map_hit else .02
                    request_timeout = float(seed_config.get(
                        'hit_timeout_s' if map_hit else 'miss_timeout_s', request_timeout))
                self.stats['ik_candidates'] += 1
                stage_key = str(degradation_stage)
                solutions = []
                roll_deg = float(view['roll_deg'])
                flange_goal = camera_goal @ self.camera_flange
                context = dict(stage=stage, marker_id=mid, station_xy_yaw=site,
                    current_q=current, home_q=home, degradation_stage=degradation_stage,
                    view_tier=view_tier, marker_world=view['marker_world'],
                    camera_goal_world=view['camera'], intrinsics=self.intrinsics, image_shape=self.shape,
                    station_source=station_source, model_sha256=self.robot_model_sha256,
                    collision_map_sha256=self.collision_map_sha256,
                    avoid_collisions=True, ik_group='rm_group', ik_link='Link6', frame='base_link')
                def record_request(request):
                    original_rank = batch_indices[request['seed_rank']]
                    source = seed_sources[original_rank][1]
                    self.stats['ik_calls_by_stage'][stage_key] = (
                        self.stats['ik_calls_by_stage'].get(stage_key, 0) + 1)
                    self.stats['ik_ms_by_stage'][stage_key] = (
                        self.stats['ik_ms_by_stage'].get(stage_key, 0.) + request['duration_ms'])
                    entry = dict(view_candidate_id=candidate_id, station=self.station,
                        base_height_m=site_height, camera_roll_deg=roll_deg, tcp_target_pose=flange_goal,
                        prefilter_result='passed', prescore=prescore, rm4d_hit=map_hit,
                        rm4d_seed_count=len(seeds)-2,
                        rm4d_seed_count_in_request_list=sum(label == 'rm4d' for _, label in seed_sources),
                        seed_source=source,
                        seed_rank=original_rank, seed_batch=batch_number, timeout_s=request_timeout,
                        ik_success=request['ik_success'], ik_duration_ms=request['duration_ms'],
                        cache_hit=request.get('cache_hit', False),
                        collision_valid=(False if request['reason'] == 'collision_or_state_invalid'
                                         else True if request['reason'] in ('accepted', 'duplicate_solution')
                                         else None),
                        cost={}, path_valid=None, selected=False,
                        ik_accepted=request['accepted'], ik_reason=request['reason'],
                        seed=request['seed'], solution=request['solution'],
                        sent=request.get('sent'), transport_status=request.get('transport_status'),
                        error_code=request.get('error_code'), fk_position_error_m=request.get('fk_position_error_m'),
                        fk_orientation_error_rad=request.get('fk_orientation_error_rad'), **context)
                    self.record_ik(entry)
                first_request = len(self.ik_records)
                previous_solutions = []
                eligible_solutions = []
                batches = seed_batches(seed_sources, self.staged_ik)
                for batch_number, batch_indices in enumerate(batches, 1):
                    solutions = []
                    for joints in self.ik(flange_goal, [seed_list[index] for index in batch_indices],
                                          on_request=record_request, timeout_s=request_timeout,
                                          max_solutions=self.optimization.get('max_solutions_per_roll')
                                          if seed_enabled else None,
                                          cache=self.ik_solution_cache if seed_config.get('cache_ik') else None,
                                          cache_mode=seed_config.get('cache_ik_mode', 'rounded_success'),
                                          cache_context=(self.station, tuple(map(float, site)), site_height),
                                          existing_solutions=previous_solutions):
                        previous_solutions.append(joints)
                        actual_flange = self.fk(joints)
                        actual_camera = actual_flange @ self.flange_camera
                        solutions.append((joints, actual_camera, actual_flange, roll_deg))
                        roll_seeds.setdefault(int(view['tier']), []).append((roll_deg, joints.copy()))
                    candidate_requests = self.ik_records[first_request:]
                    eligible_solutions = []
                    cost_config = cross_roll
                    weights = cost_config.get('weights', {})
                    for joints, camera, flange, roll in solutions:
                        margin = float(np.min(1-np.abs(joints)/np.array([3.1,2.268,2.355,3.1,2.233,6.28])))
                        dq = float(np.max(np.abs(joints-current)))
                        def mark_view(valid, reason):
                            for record in candidate_requests:
                                if record['solution'] is not None and np.allclose(record['solution'], joints):
                                    record.update(view_valid=valid, view_reason=reason)

                        if dq > dq_limit or margin < margin_limit:
                            mark_view(False, 'view_degradation_limit')
                            self.reject(stage, 'view_degradation_limit', q=joints, dq_rad=dq,
                                        joint_margin=margin, **details)
                            continue
                        camera_world = base_tf(site, site_height) @ camera
                        marker = view['marker_world']
                        reason = self.world.visible(marker, camera_world, self.intrinsics, self.shape)
                        if reason:
                            mark_view(False, reason)
                            self.reject(stage, reason, **details)
                            continue
                        pe, ae = errors(self.fk(joints), flange)
                        if pe > .001 or ae > np.deg2rad(.5) or not self.valid(joints):
                            mark_view(False, 'discrete_ik_fk_or_collision')
                            self.reject(stage, 'discrete_ik_fk_or_collision', q=joints, **details)
                            continue
                        mark_view(True, 'accepted')
                        singularity = self.singularity_penalty(joints)
                        cost = dict(joint_distance=dq, joint_margin=1.-margin,
                                    singularity=singularity, clearance_penalty=0.)
                        total_cost = (float(weights.get('joint_distance', 1.0))*cost['joint_distance'] +
                                      float(weights.get('joint_margin', .25))*cost['joint_margin'] +
                                      float(weights.get('singularity', .02))*cost['singularity'] +
                                      float(weights.get('clearance', 0.))*cost['clearance_penalty'])
                        eligible_solutions.append((total_cost, joints, camera, flange, roll,
                                                   margin, dq, cost))
                    eligible_solutions.sort(key=lambda item: item[0])
                    for total_cost, joints, camera, flange, roll, margin, dq, cost in eligible_solutions:
                        if cross_roll_enabled:
                            pending_roll_solutions.append((
                                total_cost, joints, camera, flange, roll, margin, dq, cost,
                                view, candidate_id, site_height))
                            continue
                        outbound = self.plan(current, self.joints_goal(joints), .55)
                        if outbound is None or not self.audit(np.vstack([current, self.trajectory_q(outbound)])):
                            for record in self.ik_records:
                                if record.get('view_candidate_id') == candidate_id and record.get('solution') is not None and np.allclose(record['solution'], joints):
                                    record['path_valid'] = False
                                    record['cost'] = dict(cost, total=total_cost)
                            self.reject(stage, 'no_valid_arm_outbound_path', q=joints, **details)
                            continue
                        inbound = self.plan(joints, self.joints_goal(home), .55)
                        if inbound is None or not self.audit(np.vstack([joints, self.trajectory_q(inbound)])):
                            for record in self.ik_records:
                                if record.get('view_candidate_id') == candidate_id and record.get('solution') is not None and np.allclose(record['solution'], joints):
                                    record['path_valid'] = False
                                    record['cost'] = dict(cost, total=total_cost)
                            self.reject(stage, 'no_valid_arm_home_path', q=joints, **details)
                            continue
                        for record in self.ik_records:
                            if record.get('view_candidate_id') == candidate_id:
                                if record.get('solution') is not None and np.allclose(record['solution'], joints):
                                    record['selected'] = True
                                    record['path_valid'] = True
                                    record['cost'] = dict(cost, total=total_cost)
                        if self.optimization.get('roll_select_mode') == 'pruned':
                            for deferred_view, deferred_hit in deferred_rolls.get(int(view['tier']), []):
                                self.reject(stage, 'roll_top_k_pruned_after_success', id=mid,
                                            tier=int(view['tier']),
                                            camera_roll_deg=float(deferred_view['roll_deg']),
                                            rm4d_hit=deferred_hit,
                                            retained_top_k=int(self.optimization.get('roll_top_k', 2)))
                        data = dict(view, q=joints, camera_world=camera_world, camera_base=camera,
                                    flange_base=flange, base_height_m=site_height, joint_margin=margin,
                                    camera_roll_deg=float(roll), camera_roll_mode='optical_axis_local',
                                    joint_delta_rad=dq, arm_outbound=self.trajectory_q(outbound),
                                    arm_home=self.trajectory_q(inbound))
                        ranks = [record['seed_rank'] for record in self.ik_records[first_request:]
                                 if record.get('selected')]
                        data.update(seed_batch=batch_number, first_executable_seed_rank=min(ranks) if ranks else None,
                                    suppressed_seed_calls=len(seed_list) - (len(self.ik_records) - first_request))
                        for record in self.ik_records[first_request:]:
                            if record.get('selected'):
                                record.update(selected_seed_batch=batch_number,
                                              selected_outbound_joint_travel_rad=np.abs(np.diff(
                                                  self.trajectory_q(outbound), axis=0)).sum())
                        return data, outbound
                if not cross_roll_enabled or not eligible_solutions:
                    self.reject(stage, 'no_accepted_camera_roll_solution', **details)
        if cross_roll_enabled and pending_roll_solutions:
            selected, trajectory = select_ranked_roll_solution(pending_roll_solutions)
            if selected is not None:
                return selected, trajectory
        self.reject(stage, 'view_search_limit_or_exhausted', id=mid, station=self.station)
        return None, None

    def singularity_penalty(self, joints):
        frames = self.model.frames(joints)
        endpoint = frames[-1][:3, 3]
        columns = []
        for index, origin in enumerate(self.model.origins):
            joint_frame = frames[index] @ origin
            axis = joint_frame[:3, 2]
            point = joint_frame[:3, 3]
            columns.append(np.r_[np.cross(axis, endpoint-point), axis])
        minimum_singular_value = float(np.linalg.svd(np.column_stack(columns), compute_uv=False)[-1])
        return 1. / max(minimum_singular_value, 1e-3)

    def normalize_seed(self, seed, current):
        seed = np.asarray(seed, dtype=float).copy()
        if seed.shape != (6,) or not np.isfinite(seed).all():
            return None
        limits = np.asarray(self.model.limits, dtype=float)
        for joint in (0, 5):
            equivalents = [seed[joint] + 2*np.pi*turn for turn in range(-2, 3)]
            equivalents = [value for value in equivalents
                           if limits[joint, 0] <= value <= limits[joint, 1]]
            if not equivalents:
                return None
            seed[joint] = min(equivalents, key=lambda value: abs(value-current[joint]))
        if np.any(seed < limits[:, 0]) or np.any(seed > limits[:, 1]):
            return None
        return seed

    def seed_margin(self, seed):
        limits = np.asarray(self.model.limits, dtype=float)
        span = limits[:, 1] - limits[:, 0]
        normalized = np.minimum(seed-limits[:, 0], limits[:, 1]-seed) / span
        return float(np.min(normalized))

    def seed_score(self, seed, current, weights, margin_weight):
        joint_distance = float(np.linalg.norm((seed-current) * weights))
        return joint_distance - margin_weight*self.seed_margin(seed)

    def roll_prefilter(self, target, config, site_height):
        shoulder = np.asarray(self.model.origins[0][:3, 3], dtype=float)
        lengths = np.linalg.norm([origin[:3, 3] for origin in self.model.origins[1:]], axis=1)
        outer_radius = float(np.sum(lengths))
        inner_radius = max(0., float(np.max(lengths) - (np.sum(lengths)-np.max(lengths))))
        distance = float(np.linalg.norm(target[:3, 3] - shoulder))
        if config.get('reach_shell', False) and not inner_radius <= distance <= outer_radius:
            return 'reach_shell'
        # target 在 base_link；site_height 是 base_link 相对地面的高度。
        if (config.get('safe_height', False) and
                target[2, 3] + float(site_height) < float(config.get('safe_height_m', .12))):
            return 'safe_height'
        if config.get('chassis_envelope', False):
            clearance = float(config.get('chassis_clearance_m', .02))
            # 与 sync_scene 中 chassis BOX 完全相同：base_link 下以 z=.05-site_height
            # 为中心、尺寸 FOOTPRINT x 0.10 m；clearance 对三轴均匀扩张。
            center = np.array([0., 0., .05-float(site_height)])
            half = np.array([FOOTPRINT[0]/2, FOOTPRINT[1]/2, .05]) + clearance
            if np.all(np.abs(target[:3, 3] - center) <= half):
                return 'chassis_envelope'
        return None

    def select_station(self, start):
        view_sets = {mid: list(self.view_tiers(obs)) for mid, obs in sorted(self.known.items())}
        if not all(view_sets.values()):
            raise RuntimeError('no_geometrically_visible_view_for_target')
        ranked = self.sites(start, view_sets)
        ready = []
        for candidate in ranked[:self.args.station_budget*3]:
            path = self.world.path(start[:3], candidate['pose'])
            if path is None:
                self.reject('navigation', 'no_checked_path', **candidate)
                continue
            costs = path_cost(path)
            base_cost = (costs['xy_m'] + .15*costs['yaw_rad'] +
                         .50*abs(float(candidate['height_hint_m'])-start[3]))
            rank = tuple(candidate['lower_cost'][:-1]) + (base_cost,)
            ready.append((rank, dict(candidate, base_path=path, base_cost=costs, cost=base_cost)))
        for candidate in ranked[self.args.station_budget*3:]:
            self.reject('station', 'navigation_shortlist_limit', **candidate)
        ready.sort(key=lambda item: item[0])
        for self.station, (_, candidate) in enumerate(ready[:self.args.station_budget], 1):
            site = candidate['pose']
            self.event('checking_station', station=self.station, site=site, cost=candidate['cost'])
            self.sync_scene(site, candidate['height_hint_m'])
            home = candidate['station_home']
            if not self.valid(home):
                self.reject('station', 'home_in_collision', **candidate)
                continue
            planned = {}
            planned_height = float(candidate['height_hint_m'])
            for mid, views in view_sets.items():
                planned[mid], _ = self.choose_view(mid, views, site, home,
                                                   stage='station_view', current_height=planned_height, home=home,
                                                   station_source=candidate['source'])
                if planned[mid] is None:
                    self.reject('station', 'incomplete_arm_coverage', failed_id=mid, **candidate)
                    break
                planned_height = float(planned[mid]['base_height_m'])
                self.stats['planned_views'][str(mid)] = dict(
                    tier=int(planned[mid]['tier']), stage=int(planned[mid]['degradation_stage']),
                    flange_horizontal_reach_m=float(np.linalg.norm(planned[mid]['flange_base'][:2, 3])))
            else:
                path4 = np.array([
                    np.r_[point, start[3] if index < len(candidate['base_path']) - 1 else
                          planned[min(planned)]['base_height_m']]
                    for index, point in enumerate(candidate['base_path'])])
                if any(not self.world.segment_free(a, b) for a, b in
                       zip(np.vstack([start, path4])[:-1], np.vstack([start, path4])[1:])):
                    self.reject('station', 'navigation_height_transition_collision', **candidate)
                    continue
                transport_spheres_before = self.world.spheres
                self.world.spheres = list(transport_spheres(self.model, home))
                heights = [float(path4[-1, 3])] + [float(planned[mid]['base_height_m'])
                                                    for mid in sorted(planned)]
                height_path = [np.r_[site, height] for height in heights]
                height_path_free = all(self.world.segment_free(a, b) for a, b in
                                       zip(height_path[:-1], height_path[1:]))
                self.world.spheres = transport_spheres_before
                if not height_path_free:
                    self.reject('station', 'inspection_height_transition_collision', **candidate)
                    continue
                for _, other in ready[self.station:]:
                    self.reject('station', 'higher_rank_cost_or_not_needed', **other)
                data = dict(candidate, arm_views=planned,
                            height_candidates_m=self.height_candidates,
                            frame='world', start_pose=start, transport_q_rad=self.home)
                data['base_path'] = path4
                self.stats['station_gap_m'] = candidate['station_gap_m']
                self.stats['minimum_target_distance_m'] = candidate['minimum_target_distance_m']
                self.stats['base_facing_offset_deg'] = candidate['base_facing_offset_deg']
                self.write('selected_station.json', data)
                return data
        raise RuntimeError('no_single_station_with_checked_full_coverage')

    def drive(self, path, target_height, *, deadline=None, cancelled=lambda: False):
        def wait_action(done, allotted):
            end = time.monotonic() + allotted
            if deadline is not None:
                end = min(end, deadline)
            self.until(lambda: done() or cancelled(), max(0., end-time.monotonic()))
            if cancelled():
                raise RuntimeError('simulation_base_cancelled')

        if not self.base_client.wait_for_server(timeout_sec=8):
            raise RuntimeError('simulation_base_action_missing')
        if not np.all(np.abs(self.base-np.r_[path[0], self.base[3]]) < [.006, .006, .01, .006]) or not self.arrived_home():
            raise RuntimeError('base_drive_start_or_transport_posture_changed')
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = BASE_NAMES
        elapsed = .25
        path4 = np.array([np.r_[waypoint, self.base[3] if index < len(path)-1 else target_height]
                          for index, waypoint in enumerate(path)])
        # A one-point trajectory is used for a pure height change. Adding a
        # duplicate current point makes the Gazebo spline controller retain a
        # stale interpolation segment after the action reports success.
        checked_path = np.vstack([self.base.copy(), path4])
        if any(not self.world.segment_free(a, b) for a, b in zip(checked_path[:-1], checked_path[1:])):
            raise RuntimeError('base_path_collision_or_height_transition_failed')
        if len(path4) == 1:
            elapsed += max(.4, abs(target_height-self.base[3])/.05)
        times = [elapsed]
        for index, waypoint in enumerate(path4):
            if index:
                delta = np.abs(waypoint-path4[index-1])
                elapsed += max(.40, np.linalg.norm(delta[:2])/.28, delta[2]/.45, delta[3]/.08)
                times.append(elapsed)
        for waypoint, point_time in zip(path4, times):
            nanoseconds = round(point_time*1e9)
            command = waypoint.copy()
            command[3] -= BASE_HEIGHT_OFFSET
            point = JointTrajectoryPoint(positions=command.tolist())
            point.velocities = [0.] * len(BASE_NAMES)
            point.time_from_start.sec, point.time_from_start.nanosec = divmod(nanoseconds, 10**9)
            goal.trajectory.points.append(point)
        target = path4[-1].copy()
        self.event('base_drive_begin', target_pose=target, start_pose=self.base)

        def close_to_target():
            return self.base is not None and np.all(
                np.abs(self.base-target) <= [.006, .006, .012, .006])

        def send_hold_retry():
            """Give a lagging simulated controller one short settling goal."""
            retry = FollowJointTrajectory.Goal()
            retry.trajectory.joint_names = BASE_NAMES
            current = self.base.copy()
            duration = max(1.0, abs(target[3]-current[3])/.05)
            for values, seconds in ((target, duration),):
                command = values.copy()
                command[3] -= BASE_HEIGHT_OFFSET
                point = JointTrajectoryPoint(positions=command.tolist())
                point.velocities = [0.] * len(BASE_NAMES)
                point.time_from_start.sec, point.time_from_start.nanosec = divmod(
                    round(seconds*1e9), 10**9)
                retry.trajectory.points.append(point)
            future = self.base_client.send_goal_async(retry)
            wait_action(future.done, 5)
            retry_handle = future.result()
            if not retry_handle.accepted:
                return False
            retry_result = retry_handle.get_result_async()
            try:
                wait_action(retry_result.done, 8)
            except RuntimeError:
                retry_handle.cancel_goal_async()
                self.spin(.5)
                raise
            return int(retry_result.result().result.error_code) == 0

        self.log_base = True
        try:
            future = self.base_client.send_goal_async(goal)
            try:
                wait_action(future.done, 5)
            except RuntimeError:
                def cancel_when_accepted(done):
                    late = done.result()
                    if late is not None and late.accepted:
                        late.cancel_goal_async()
                future.add_done_callback(cancel_when_accepted)
                self.spin(.5)
                raise
            handle = future.result()
            if not handle.accepted:
                raise RuntimeError('simulation_base_goal_rejected')
            result = handle.get_result_async()
            try:
                wait_action(result.done, elapsed*3 + 20)
            except RuntimeError:
                handle.cancel_goal_async()
                self.spin(.5)
                raise
            action_result = result.result()
            error_code = int(action_result.result.error_code)
            if action_result.status != 4 or error_code not in (0, -5):
                raise RuntimeError('simulation_base_execution_failed: '+str(action_result))
            # The controller can finish before the final joint-state sample is
            # delivered, especially for a pure height change. Wait on measured
            # feedback instead of treating the action result as physical arrival.
            settled = False
            try:
                wait_action(close_to_target, max(8., elapsed*2.))
                settled = True
            except RuntimeError:
                if error_code == -5 and send_hold_retry():
                    wait_action(close_to_target, 8.)
                    settled = True
            if not settled:
                raise RuntimeError('simulation_base_feedback_not_settled')
            # A successful action can still leave one interpolation segment in
            # flight. Sample after that segment so callers receive the same
            # physical pose that the next camera observation uses.
            self.spin(.30)
            wait_action(close_to_target, 8.)
        finally:
            self.log_base = False
        if not self.base_samples or self.world.occupied(self.base[:3], self.base[3]) or any(
                self.world.occupied(np.array(row[1:4]), row[4]) for row in self.base_samples[::5]):
            raise RuntimeError('actual_base_occupancy_failed')
        if not np.all(np.abs(self.base-target) <= [.006, .006, .012, .006]):
            raise RuntimeError('actual_base_arrival_error')
        self.event('base_drive_end', target_pose=target, actual_pose=self.base)
        return self.base.copy()

    def arrived_home(self):
        return np.max(np.abs(self.q()-self.home)) < .008

    def current_frame_matches_view(self, measured, views, selected_stage):
        """仅当新鲜帧仍落在当前已选且最佳可用降级档的视点容差内时复用。"""
        camera = np.asarray(measured['camera_world'], dtype=float)
        matching = []
        for view in views:
            if int(view['degradation_stage']) != int(selected_stage):
                continue
            position_error = float(np.linalg.norm(camera[:3, 3]-view['camera'][:3, 3]))
            _, rotation_error = errors(camera, view['camera'])
            if position_error <= .001 and rotation_error <= np.deg2rad(.5):
                matching.append((position_error, rotation_error, view))
        if not matching:
            return None, 'current_pose_outside_selected_view_tolerance'
        return min(matching, key=lambda item: (item[0], item[1]))[2], 'current_pose_still_valid'

    def confirm(self, selection, actual):
        self.sync_scene(actual[:3], actual[3])
        self.report['base_arrived'] = True
        self.report['actual_base_pose'] = actual
        self.report['planned_base_cost'] = selection['base_cost']
        self.report['station_gap_m'] = selection['station_gap_m']
        self.report['minimum_target_distance_m'] = selection['minimum_target_distance_m']
        self.report['base_facing_offset_deg'] = selection['base_facing_offset_deg']
        self.event('base_arrived', actual_pose=actual)
        # 到站后先以 Home 姿态重新采集一帧，作为所有目标的实时基准。
        self.home = np.asarray(selection['station_home']).copy()
        self.transit(self.home)
        self.world.spheres = list(transport_spheres(self.model, self.home))
        self.event('station_home_aligned', link1_yaw_rad=float(self.q()[0]),
                   base_facing_offset_deg=selection['base_facing_offset_deg'])
        home_observation_started = time.monotonic()
        self.spin(.25)
        home_found, home_frame = self.observation()
        home_observation_wall_s = time.monotonic() - home_observation_started
        self.save_frame(self.out/'base_arrival_home', home_frame)
        self.report['base_arrival_home_ids'] = sorted(home_found)
        current_height = float(actual[3])
        for mid in sorted(selection['arm_views']):
            target_started = time.monotonic()
            phase_times = {'home_observation_wall_s': home_observation_wall_s}
            probe_used = False
            probe_frame = None
            probe_found = {}
            scout = selection['arm_views'][mid]
            measured_home = home_found.get(mid)
            if measured_home is None:
                self.reject('arrival', 'marker_not_reacquired_at_home', id=mid)
            # Home is recorded for acceptance, but a target can be outside
            # its FOV. Probe the already selected target view with the current
            # base pose and use that fresh RGB-D result for re-planning.
            if measured_home is None:
                probe_used = True
                probe_started = time.monotonic()
                probe_height = float(scout['base_height_m'])
                if abs(probe_height-current_height) > .006:
                    actual = self.drive([actual[:3]], probe_height)
                    current_height = float(actual[3])
                self.sync_scene(actual[:3], actual[3])
                self.transit(scout['q'])
                self.spin(.25)
                probe_found, probe_frame = self.observation()
                phase_times['probe_wall_s'] = time.monotonic() - probe_started
                if mid in probe_found:
                    measured_home = probe_found[mid]
                    self.save_frame(self.out/f'id{mid}_arrival_probe', probe_frame, measured_home)
                self.transit(self.home)
            if measured_home is None:
                raise RuntimeError(f'arrival_home_remeasurement_missing:{mid}')
            fresh_search_started = time.monotonic()
            views = list(self.view_tiers(measured_home))
            planned_stage = int(scout['degradation_stage'])
            preferred_views = [view for view in views
                               if int(view['degradation_stage']) >= planned_stage]
            final, trajectory = self.choose_view(mid, preferred_views, actual[:3], self.home,
                                                 stage='arrival_view', current_height=current_height)
            if final is None and planned_stage > 0:
                final, trajectory = self.choose_view(mid, views, actual[:3], self.home,
                                                     stage='arrival_view_fallback',
                                                     current_height=current_height)
            phase_times['initial_fresh_search_wall_s'] = time.monotonic() - fresh_search_started
            if final is None:
                self.reject('arrival', 'fresh_view_search_failed', id=mid)
                raise RuntimeError(f'arrival_view_not_confirmed:{mid}')
            confirmed = final
            target_height = float(final['base_height_m'])
            if abs(target_height-current_height) > .006:
                self.transit(self.home)
                actual = self.drive([actual[:3]], target_height)
                self.sync_scene(actual[:3], actual[3])
                current_height = float(actual[3])
            view_motion_started = time.monotonic()
            self.transit(final['q'])
            phase_times['selected_view_motion_wall_s'] = time.monotonic() - view_motion_started
            self.spin(.25)
            remeasure_started = time.monotonic()
            found, frame = self.observation()
            phase_times['selected_view_remeasure_wall_s'] = time.monotonic() - remeasure_started
            if mid not in found:
                self.reject('arrival', 'marker_not_reacquired', id=mid, q=self.q())
                raise RuntimeError(f'arrival_d455_remeasurement_missing:{mid}')
            measured = found[mid]
            drift, _ = errors(measured['marker_world'], self.known[mid]['marker_world'])
            base_error = np.abs(self.base-actual)
            if drift > .10 or not np.all(base_error < [.006, .006, .012, .006]):
                self.reject('arrival', 'base_drift_or_marker_relocation', id=mid,
                            drift_m=drift, base_pose=self.base, expected_base=actual,
                            base_error=base_error)
                raise RuntimeError(f'arrival_remeasurement_inconsistent:{mid}')
            self.save_frame(self.out/f'id{mid}_remeasure', frame, measured)
            refreshed_views = list(self.view_tiers(measured))
            if self.flow_optimization.get('remeasure_frame_reuse', False):
                matched_view, reuse_reason = self.current_frame_matches_view(
                    measured, refreshed_views, int(confirmed['degradation_stage']))
                reuse_current_frame = matched_view is not None
            else:
                matched_view, reuse_reason = None, 'feature_disabled'
                reuse_current_frame = False
            target_metrics = dict(home_detected=mid in home_found,
                                  home_stamp_s=float(home_frame['stamp_s']),
                                  probe_used=probe_used,
                                  probe_stamp_s=(float(probe_frame['stamp_s']) if probe_frame else None),
                                  probe_detected=mid in probe_found,
                                  phase_wall_s=phase_times,
                                  refreshed_marker_pnp=measured['marker_world'],
                                  base_feedback=self.base.copy(),
                                  current_camera_pose=measured['camera_world'],
                                  selected_degradation_stage=int(confirmed['degradation_stage']),
                                  matched_refreshed_view=matched_view,
                                  frame_reuse=False, reuse_decision=reuse_reason)
            # Current pose fails or a better degradation tier remains: retain the
            # existing fresh-PnP search and its collision/path checks.
            if not reuse_current_frame:
                confirmation_search_started = time.monotonic()
                confirmed, trajectory = self.choose_view(
                    mid, refreshed_views, actual[:3], self.q(),
                    stage='arrival_view_confirmed', current_height=float(self.base[3]))
                phase_times['refreshed_view_search_wall_s'] = time.monotonic() - confirmation_search_started
                if confirmed is None:
                    raise RuntimeError(f'arrival_view_not_confirmed_after_remeasurement:{mid}')
            if abs(float(confirmed['base_height_m'])-self.base[3]) > .006:
                self.transit(self.home)
                actual = self.drive([actual[:3]], float(confirmed['base_height_m']))
                self.sync_scene(actual[:3], actual[3])
                confirmed, trajectory = self.choose_view(
                    mid, list(self.view_tiers(measured)), actual[:3], self.q(),
                    stage='arrival_view_height_confirmed', current_height=float(actual[3]),
                    fixed_height=True)
                if confirmed is None:
                    raise RuntimeError(f'arrival_view_height_not_confirmed:{mid}')
            target_metrics['confirmed_view'] = confirmed
            target_metrics['marker_displacement_m'] = drift
            self.write(f'id{mid}_confirmed_view.json', dict(confirmed, base_pose=self.base.copy(),
                       measurement_stamp_s=frame['stamp_s'], marker_displacement_m=drift,
                       frame_reused_as_photo=reuse_current_frame, reuse_decision=reuse_reason,
                       matched_refreshed_view=matched_view))
            if reuse_current_frame:
                target_metrics['frame_reuse'] = True
                target_metrics['extra_view_motion'] = False
                final_capture_started = time.monotonic()
                self.save_frame(self.out/f'id{mid}_photo', frame, measured)
                phase_times['final_photo_wall_s'] = time.monotonic() - final_capture_started
                self.event('remeasure_frame_reused_as_photo', mid,
                           reason=reuse_reason, stamp_s=frame['stamp_s'],
                           degradation_stage=confirmed['degradation_stage'])
            else:
                target_metrics['frame_reuse'] = False
                target_metrics['extra_view_motion'] = True
                view_motion_started = time.monotonic()
                self.run_trajectory(trajectory)
                phase_times['confirmed_view_motion_wall_s'] = time.monotonic() - view_motion_started
                final_capture_started = time.monotonic()
                self.spin(.25)
                found, frame = self.observation()
                if mid not in found or not np.all(np.abs(self.base-actual) < [.006, .006, .012, .006]):
                    raise RuntimeError(f'capture_fresh_marker_or_station_feedback_missing:{mid}')
                self.save_frame(self.out/f'id{mid}_photo', frame, found[mid])
                phase_times['final_photo_wall_s'] = time.monotonic() - final_capture_started
            phase_times['arrival_to_photo_wall_s'] = time.monotonic() - target_started
            self.report['arrival_target_metrics'][str(mid)] = target_metrics
            self.report['photos'].append(mid)
            self.event('photo_saved', mid, camera=confirmed['camera_base'], q=confirmed['q'],
                       base_height_m=float(self.base[3]))
            self.transit(self.home)
            current_height = float(self.base[3])

    def replay_station_nominations(self, pool_path, selected_station):
        """只改变站位提名，三组共用冻结 PnP、几何排序与固定非地图 Seed。"""
        tick = time.perf_counter()
        xy_by_source = {name: {} for name in ('old_map_inverse', 'new_map_inverse',
                                              'geometric_fallback')}
        raw = Counter()
        queries = Counter()
        # input_snapshot 是 generation_events 的首条记录。只读这一条，
        # 不再遍历约 1.68 GB 的其余候选和查询事件；从冻结 PnP 与地图索引
        # 重算 5,800 个逆查，恢复量化集合及各格首个真实 XY 代表。
        snapshot = next(iter_json_array(pool_path, 'generation_events'), None)
        if snapshot is None:
            raise RuntimeError('station nomination replay is missing the frozen PnP snapshot')
        if snapshot.get('kind') != 'input_snapshot':
            raise RuntimeError('first frozen generation event is not input_snapshot')
        nomination_read_ms = (time.perf_counter()-tick)*1000
        from maps import CheckedRM4D
        proposal_maps = {'old_map_inverse': self.map.reduction}
        new_reduction = CheckedRM4D(self.map_config)
        with np.load(self.args.candidate_new_map/'rm4d.npz', allow_pickle=False) as index:
            new_keys = index['keys']
            if str(index['fingerprint']) != json.loads(
                    (self.args.candidate_new_map/'manifest.json').read_text())['fingerprint']:
                raise RuntimeError('new map index fingerprint mismatch')
            if len(new_keys):
                new_reduction.map[tuple(new_keys.T)] = True
        proposal_maps['new_map_inverse'] = new_reduction
        query_started = time.perf_counter()
        for height in snapshot['heights']:
            for marker_id, views in sorted(snapshot['views'].items(), key=lambda item: int(item[0])):
                for view in self.roll_group_samples(views, 9):
                    flange = np.asarray(view['camera']) @ self.camera_flange
                    for source, reduction in proposal_maps.items():
                        points = inverse_xy(reduction, flange, float(height))
                        raw[source] += len(points)
                        queries[source] += 1
                        for point in points:
                            key = tuple(np.round(point/.05).astype(int))
                            # 与在线 sites() 的赋值语义一致：同一量化格的后续
                            # 原始提名覆盖此前代表点。
                            xy_by_source[source][key] = (np.asarray(point), source)
        center_markers = np.asarray(list(snapshot['markers'].values()))
        center = center_markers[:, :2, 3].mean(axis=0)
        normal = center_markers[:, :2, 2].mean(axis=0)
        normal /= np.linalg.norm(normal)
        tangent = rot(np.pi/2) @ normal
        for offset in (-.24, -.12, 0., .12, .24):
            for gap in (.70, .78, .86, .94, 1.00):
                point = center + gap*normal + offset*tangent
                key = tuple(np.round(point/.05).astype(int))
                xy_by_source['geometric_fallback'].setdefault(
                    key, (np.asarray(point), 'geometric_fallback'))
                raw['geometric_fallback'] += 1
                queries['geometric_fallback'] += 1
        query_recompute_ms = (time.perf_counter()-query_started)*1000
        start = np.asarray(snapshot['start_pose'])
        markers = np.asarray(list(snapshot['markers'].values()))
        center = markers[:, :2, 3].mean(axis=0)
        normal = markers[:, :2, 2].mean(axis=0)
        normal /= np.linalg.norm(normal)
        tangent = rot(np.pi/2) @ normal
        transport_home = np.asarray(selected_station['transport_q_rad'])
        self.world.spheres = list(transport_spheres(self.model, transport_home))
        zero_home = transport_home.copy()
        zero_home[0] = 0.
        look = (self.model.fk(zero_home) @ self.flange_camera)[:2, 2]
        mounting_yaw = np.arctan2(look[1], look[0])
        old, new, geometric = xy_by_source.values()
        if self.args.candidate_unique_station_replay:
            shared_keys = old.keys() & new.keys()
            exclusive_keys = new.keys() - old.keys()
            cases = {
                'N-new-exclusive': {key: new[key] for key in exclusive_keys},
                'N-shared-control': {key: old[key] for key in shared_keys},
            }
        else:
            cases = {'N-old': old, 'N-new': new, 'N-new+geometry': geometric | new}
        all_selected = {}
        filters = {}
        for name, xy in cases.items():
            tick = time.perf_counter()
            self.event('replaying_station_nomination', source_group=name)
            prior_rejections = self.reasons.copy()
            sites = self.filter_station_xy(xy, start, markers, center, normal, tangent,
                                           zero_home, mounting_yaw)
            group_rejections = dict(self.reasons - prior_rejections)

            def station_key(row):
                site = row[0]
                cost = path_cost(np.array([start[:3], site]))
                return (cost['xy_m'] + .15*cost['yaw_rad'], *site)

            sites.sort(key=station_key)
            top_k = (5 if self.args.candidate_unique_station_replay
                     else self.args.candidate_pool_top_k)
            filter_ms = (time.perf_counter()-tick)*1000
            groups = all_selected[name] = {}
            station_rows = []
            valid_stations = []
            view_ms = 0.
            considered = 0
            for site, source, home, _ in sites:
                if len(valid_stations) >= top_k:
                    break
                considered += 1
                station = dict(rank=len(valid_stations)+1, pose=site.tolist(), source=source,
                               direct_geometry_cost=station_key((site,))[0],
                               station_xy_key=np.round(site[:2]/.05).astype(int).tolist(),
                               fixed_seed=home.tolist(), heights=[],
                               base_path_wall_ms=0.)
                # 与在线流程一样先检查底盘 XY/yaw；各候选高度另检查最终升降段。
                tick = time.perf_counter()
                path = self.world.path(start[:3], site)
                station['base_path_wall_ms'] = (time.perf_counter()-tick)*1000
                station['base_path_valid'] = path is not None
                station['base_path'] = None if path is None else path.tolist()
                if path is None:
                    station['reason'] = 'no_checked_base_path'
                    station_rows.append(station)
                    continue
                tick = time.perf_counter()
                flange_home = self.fk(home)
                valid_height_count = 0
                for height in snapshot['heights']:
                    path4 = np.column_stack([path, np.full(len(path), start[3])])
                    path4[-1, 3] = height
                    base_valid = all(self.world.segment_free(a, b) for a, b in
                                     zip(np.vstack([start, path4])[:-1], path4))
                    station['heights'].append(dict(height_m=height, base_path_valid=base_valid))
                    if not base_valid:
                        continue
                    valid_height_count += 1
                    inverse_base = np.linalg.inv(base_tf(site, height))
                    for marker, views in snapshot['views'].items():
                        for view in views:
                            camera_world = np.asarray(view['camera'])
                            camera_goal = inverse_base @ camera_world
                            if np.linalg.norm(camera_goal[:3, 3] - self.model.bound_center) > (
                                    self.model.bound_radius + np.linalg.norm(self.flange_camera[:3, 3]) + .001):
                                continue
                            target = camera_goal @ self.camera_flange
                            pe, ae = errors(flange_home, target)
                            stage = view['degradation_stage']
                            identity = [site.tolist(), height, marker, stage, view['tier'],
                                        view['roll_deg'], view['camera']]
                            candidate_id = hashlib.sha256(json.dumps(identity).encode()).hexdigest()[:20]
                            row = dict(candidate_id=candidate_id, marker_id=int(marker),
                                       station_rank=station['rank'], station_pose=site.tolist(),
                                       base_height_m=height, degradation_stage=stage,
                                       camera_roll_deg=view['roll_deg'], marker_world=view['marker_world'],
                                       tcp_target_pose=target.tolist(), station_home=home.tolist(),
                                       geometry_score=float(pe + .15*ae))
                            group = (station['rank'], int(marker), stage)
                            chosen = groups.setdefault(group, [])
                            chosen.append(row)
                            chosen.sort(key=candidate_sort_key)
                            del chosen[top_k:]
                view_ms += (time.perf_counter()-tick)*1000
                if valid_height_count:
                    valid_stations.append(station)
                    station_rows.append(station)
                else:
                    station['reason'] = 'no_collision_free_height_transition'
                    station_rows.append(station)
            filters[name] = dict(quantized_xy=len(xy), sites_after_footprint=len(sites),
                                 station_limit=top_k,
                                 station_candidates_considered=considered,
                                 stations_beyond_limit=max(0, len(sites)-considered),
                                 shared_filter_rejections=group_rejections,
                                 filter_and_sort_ms=filter_ms, view_generation_ms=view_ms,
                                 stations=station_rows)
        intersections = {}
        for left, right in (('old_map_inverse', 'new_map_inverse'),
                            ('old_map_inverse', 'geometric_fallback'),
                            ('new_map_inverse', 'geometric_fallback')):
            a, b = xy_by_source[left].keys(), xy_by_source[right].keys()
            intersections[f'{left}:{right}'] = dict(intersection=len(a & b), union=len(a | b),
                                                    left_only=len(a - b), right_only=len(b - a),
                                                    left_only_keys=sorted(a-b), right_only_keys=sorted(b-a))
        counts = dict(raw_xy=dict(raw), queries=dict(queries), intersections=intersections,
                      input_snapshot_only_read=True,
                      nomination_snapshot_read_ms=nomination_read_ms,
                      inverse_query_recompute_ms=query_recompute_ms, filters=filters)
        return all_selected, counts

    def run_candidate_pool_ik_ablation(self):
        """对冻结目标做固定 K / 单 Seed 的实际 MoveIt IK 与双向路径精查。"""
        pool_path = self.args.candidate_pool_ik
        station_data_path = self.args.selected_station_data
        pool_stat = pool_path.stat()
        selected_station = json.loads(station_data_path.read_text())
        header = pool_header(pool_path)
        expected_scene_hash = header['collision_map_sha256']
        actual_scene_hash = hashlib.sha256(self.args.collision_map.read_bytes()).hexdigest()
        if expected_scene_hash != actual_scene_hash:
            raise RuntimeError('frozen candidate pool collision-map hash differs from replay scene')
        hand_eye = json.loads((station_data_path.parent/'hand_eye.json').read_text())
        self.flange_camera = np.asarray(hand_eye['Link6_from_camera_optical'], dtype=float)
        self.camera_flange = np.linalg.inv(self.flange_camera)
        calibration = sorted(station_data_path.parent.glob('origin_pnp_best_id*.json'))[0]
        self.intrinsics = np.asarray(json.loads(calibration.read_text())['K'])
        import cv2
        self.shape = cv2.imread(str(calibration.with_name(calibration.stem + '_depth.png')),
                                cv2.IMREAD_UNCHANGED).shape[:2]
        pool_select_tick = time.perf_counter()
        if self.args.candidate_nomination_replay:
            selected, pool_counts = self.replay_station_nominations(pool_path, selected_station)
        else:
            selected, pool_counts = select_fixed_pool_candidates(
                pool_path, self.args.candidate_pool_station, self.args.candidate_pool_top_k,
                self.args.candidate_pool_target)
            selected = {name: selected[name] for name in self.args.candidate_strategies}
        pool_select_ms = (time.perf_counter()-pool_select_tick)*1000

        from maps import MapQuery
        from run import read_raw

        map_queries = {}
        map_load_ms = {}
        for name, path in (('old_map', self.args.candidate_old_map),
                           ('new_map', self.args.candidate_new_map)):
            for filename, field in (('manifest.json', 'manifest_sha256'),
                                    ('rm4d.npz', 'index_sha256')):
                if hashlib.sha256((path/filename).read_bytes()).hexdigest() != header['candidate_maps'][name][field]:
                    raise RuntimeError(f'frozen pool {name} differs from replay {filename}')
            if self.args.candidate_nomination_replay:
                continue  # 提名组只有冻结逆查输入，精查不查询地图。
            if path.resolve() == Path(self.args.map_data).resolve():
                map_queries[name] = self.map
                continue
            tick = time.perf_counter()
            raw = read_raw(path)
            with np.load(path/'rm4d.npz', allow_pickle=False) as index:
                map_queries[name] = MapQuery(index, raw['q'], raw['pose'],
                                             self.map_config, 'rm4d', self.model)
            map_load_ms[name] = (time.perf_counter()-tick)*1000

        fixed_seed = np.asarray(selected_station['station_home'], dtype=float)
        summary = dict(
            scope=('固定候选池内真实 /compute_ik 请求、MoveIt 状态有效性及双向路径；'
                   '非全任务巡检验收'),
            pool_path=str(pool_path.resolve()), pool_file_bytes=pool_stat.st_size,
            scene_collision_map_sha256=actual_scene_hash,
            nomination_replay=self.args.candidate_nomination_replay,
            pool_selection_ms=pool_select_ms, additional_map_load_ms=map_load_ms,
            station=int(self.args.candidate_pool_station),
            target_id=self.args.candidate_pool_target,
            top_k=int(self.args.candidate_pool_top_k),
            max_seed_requests_per_candidate=1, timeout_s=.05,
            avoid_collisions=True, cache_enabled=False,
            map_seed_miss_policy='miss remains candidate; nearest map representative is still tried as its one experimental Seed',
            fixed_nonmap_seed=fixed_seed.tolist(), pool_counts=pool_counts,
            strategies={},
            limitations=[
                'A Seed failure is one finite-time request result, not a mathematical unreachable proof.',
                'All groups share frozen perception, fixed K and downstream checks; nomination groups vary the nominated station only.',
                'This experiment does not execute the robot or verify base arrival/photo acceptance.',
                'One target or one case is a representative ablation, not four-case success-rate evidence.'
            ])
        strategy_seeds = {
            'G': 'fixed', 'B-old': 'fixed', 'B-new': 'fixed',
            'S-old': 'old_map', 'S-new': 'new_map',
            'BS-old': 'old_map', 'BS-new': 'new_map',
        }
        records = []
        self.until(lambda: self.base is not None, 10)
        for strategy, groups in selected.items():
            strategy_started = time.perf_counter()
            strategy_records = []
            for group in sorted(groups):
                for rank, candidate in enumerate(groups[group], 1):
                    target = np.asarray(candidate['tcp_target_pose'], dtype=float)
                    site = np.asarray(candidate['station_pose'], dtype=float)
                    height = float(candidate['base_height_m'])
                    self.sync_scene(site, height)
                    home = np.asarray(candidate.get('station_home', fixed_seed))
                    source = strategy_seeds.get(strategy, 'fixed')
                    seed_query_ms = 0.
                    if source == 'fixed':
                        seed = fixed_seed.copy()
                    else:
                        tick = time.perf_counter()
                        values = map_queries[source].seeds(target, count=1)
                        seed_query_ms = (time.perf_counter()-tick)*1000
                        if not values:
                            raise RuntimeError(f'{source} returned no seed witnesses')
                        seed = np.asarray(values[0], dtype=float)
                    if source != 'fixed':
                        actual_hit = bool(map_queries[source].hit(target))
                        expected_hit = bool(candidate[f'{source}_hit'])
                        if actual_hit != expected_hit:
                            raise RuntimeError(f'frozen {source} hit changed for {candidate["candidate_id"]}')
                    request_rows = []
                    solutions = self.ik(
                        target, [seed], timeout_s=.05,
                        on_request=lambda row: request_rows.append(dict(
                            seed_rank=int(row['seed_rank']), seed=np.asarray(row['seed']).tolist(),
                            ik_response_success=bool(row['ik_success']),
                            moveit_error_code=row.get('error_code'),
                            state_valid=(True if row['accepted'] or row['reason'] == 'duplicate_solution'
                                         else False if row['reason'] == 'collision_or_state_invalid'
                                         else None),
                            accepted=bool(row['accepted']), reason=row['reason'],
                            client_wall_ms=float(row['duration_ms']))))
                    result = dict(
                        strategy=strategy, candidate_id=candidate['candidate_id'],
                        marker_id=int(candidate['marker_id']),
                        rank=rank, station_rank=candidate.get('station_rank'),
                        degradation_stage=int(candidate['degradation_stage']),
                        station_pose=site.tolist(), base_height_m=height,
                        camera_roll_deg=float(candidate['camera_roll_deg']),
                        old_map_hit=candidate.get('old_map_hit'),
                        new_map_hit=candidate.get('new_map_hit'),
                        seed_source=source, seed=seed.tolist(), seed_query_wall_ms=seed_query_ms,
                        ik_requests=request_rows,
                        ik_response_success=bool(request_rows and request_rows[0]['ik_response_success']),
                        state_valid=(request_rows[0]['state_valid'] if request_rows else None),
                        solution=None, view_rejection=None, outbound_path_valid=None, inbound_path_valid=None,
                        path_plan_wall_ms=0.)
                    if solutions:
                        joints = solutions[0]
                        result['solution'] = joints.tolist()
                        stage = result['degradation_stage']
                        margin = float(np.min(1-np.abs(joints)/LIMITS))
                        if (np.max(np.abs(joints-home)) > (2., 2.6, 3.)[stage] or
                                margin < (.10, .05, .02)[stage]):
                            result['view_rejection'] = 'view_degradation_limit'
                        else:
                            camera = base_tf(site, height) @ self.fk(joints) @ self.flange_camera
                            result['view_rejection'] = self.world.visible(
                                np.asarray(candidate['marker_world']), camera, self.intrinsics, self.shape)
                    if solutions and result['view_rejection'] is None:
                        tick = time.perf_counter()
                        outbound = self.plan(home, self.joints_goal(joints), .55)
                        result['outbound_path_valid'] = (
                            outbound is not None and self.audit(
                                np.vstack([home, self.trajectory_q(outbound)])))
                        if result['outbound_path_valid']:
                            inbound = self.plan(joints, self.joints_goal(home), .55)
                            result['inbound_path_valid'] = (
                                inbound is not None and self.audit(
                                    np.vstack([joints, self.trajectory_q(inbound)])))
                        else:
                            result['inbound_path_valid'] = False
                        result['path_plan_wall_ms'] = (time.perf_counter()-tick)*1000
                    strategy_records.append(result)
                    records.append(result)
            durations = [request['client_wall_ms'] for row in strategy_records
                         for request in row['ik_requests']]
            summary['strategies'][strategy] = dict(
                candidate_count=len(strategy_records),
                ik_response_success=sum(row['ik_response_success'] for row in strategy_records),
                collision_state_valid=sum(row['state_valid'] is True for row in strategy_records),
                outbound_path_valid=sum(row['outbound_path_valid'] is True for row in strategy_records),
                inbound_path_valid=sum(row['inbound_path_valid'] is True for row in strategy_records),
                fully_valid_path=sum(row['outbound_path_valid'] is True and
                                     row['inbound_path_valid'] is True for row in strategy_records),
                seed_query_wall_ms=sum(row['seed_query_wall_ms'] for row in strategy_records),
                path_plan_wall_ms=sum(row['path_plan_wall_ms'] for row in strategy_records),
                total_validation_wall_ms=(time.perf_counter()-strategy_started)*1000,
                ik_client_wall_ms=sum(durations),
                ik_wall_ms_p50=float(np.percentile(durations, 50)) if durations else None)
        summary['results'] = records
        summary['actual_ik_requests'] = sum(len(row['ik_requests']) for row in records)
        summary['moveit_planning_calls'] = self.stats.get('planning_calls', 0)
        self.write('candidate_pool_ik_ablation.json', summary)
        return summary

    def run_candidate_pool_repeatability(self):
        """随机交错执行每个唯一请求指纹恰好 N 次，并复用其候选归属。"""
        pool_path = self.args.candidate_pool_ik
        station_path = self.args.selected_station_data
        header = pool_header(pool_path)
        scene_hash = hashlib.sha256(self.args.collision_map.read_bytes()).hexdigest()
        if header['collision_map_sha256'] != scene_hash:
            raise RuntimeError('frozen candidate pool collision-map hash mismatch')
        station_data = json.loads(station_path.read_text())
        hand_eye = json.loads((station_path.parent/'hand_eye.json').read_text())
        self.flange_camera = np.asarray(hand_eye['Link6_from_camera_optical'], dtype=float)
        self.camera_flange = np.linalg.inv(self.flange_camera)
        calibration = sorted(station_path.parent.glob('origin_pnp_best_id*.json'))[0]
        self.intrinsics = np.asarray(json.loads(calibration.read_text())['K'])
        import cv2
        self.shape = cv2.imread(str(calibration.with_name(calibration.stem + '_depth.png')),
                                cv2.IMREAD_UNCHANGED).shape[:2]
        selected, counts = select_fixed_pool_candidates(
            pool_path, self.args.candidate_pool_station, self.args.candidate_pool_top_k,
            self.args.candidate_pool_target)
        selected = {name: selected[name] for name in ('G', 'B-old', 'B-new')}
        self.until(lambda: self.base is not None, 10)
        seed = np.asarray(station_data['station_home'], dtype=float)
        import xml.etree.ElementTree as ET
        model_bytes = ET.tostring(self.robot_xml, encoding='unicode').encode()
        model_sha = hashlib.sha256(model_bytes).hexdigest()
        requests = {}
        for strategy, groups in selected.items():
            for group in sorted(groups):
                for rank, candidate in enumerate(groups[group], 1):
                    target = np.asarray(candidate['tcp_target_pose'], dtype=float)
                    site = np.asarray(candidate['station_pose'], dtype=float)
                    height = float(candidate['base_height_m'])
                    scene_context = dict(collision_map_sha256=scene_hash,
                                         station_pose=np.round(site, 9).tolist(),
                                         base_height_m=height, robot_model_sha256=model_sha)
                    scene_fingerprint = hashlib.sha256(json.dumps(
                        scene_context, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
                    request_input = dict(
                        group='rm_group', ik_link='Link6', pose_frame='base_link', constraints=[],
                        seed_joint_names=list(NAMES), target_tcp=target.tolist(), seed=seed.tolist(),
                        timeout_s=.05, avoid_collisions=True, planning_scene_sync_applied=True,
                        planning_scene_fingerprint=scene_fingerprint)
                    fingerprint = hashlib.sha256(json.dumps(
                        request_input, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
                    row = requests.setdefault(fingerprint, dict(
                        input_fingerprint=fingerprint, request_input=request_input,
                        scene_context=scene_context, target=target, site=site, height=height,
                        associations=[]))
                    association = dict(strategy=strategy, candidate_id=candidate['candidate_id'],
                                       rank=rank, marker_id=int(candidate['marker_id']),
                                       degradation_stage=int(candidate['degradation_stage']),
                                       marker_world=candidate['marker_world'])
                    if not any((old['strategy'], old['candidate_id']) ==
                               (strategy, candidate['candidate_id']) for old in row['associations']):
                        row['associations'].append(association)

        rounds = self.args.candidate_repeat_count
        rng = random.Random(self.args.candidate_repeat_seed)
        tasks = []
        for repeat in range(1, rounds+1):
            block = list(requests)
            rng.shuffle(block)
            tasks.extend((fingerprint, repeat) for fingerprint in block)
        summary = dict(
            scope='case1 frozen view pool; each exact IK input fingerprint is requested exactly N times',
            pool_path=str(pool_path.resolve()), pool_sha256=file_sha256(pool_path),
            scene_collision_map_sha256=scene_hash, top_k=self.args.candidate_pool_top_k,
            repeat_count=rounds, random_seed=self.args.candidate_repeat_seed,
            timeout_s=.05, avoid_collisions=True, cache_enabled=False,
            ik_group='rm_group', ik_link='Link6', request_frame='base_link',
            planning_scene_fingerprint_fields=['collision_map_sha256', 'station_pose',
                                               'base_height_m', 'robot_model_sha256'],
            pool_counts=counts, unique_input_fingerprints=len(requests),
            randomized_request_order=[], results=[])
        started_all = time.monotonic_ns()
        for order, (fingerprint, repeat) in enumerate(tasks, 1):
            row = requests[fingerprint]
            self.sync_scene(row['site'], row['height'])
            request_rows = []
            started_ns = time.monotonic_ns()
            solutions = self.ik(row['target'], [seed], timeout_s=.05,
                                on_request=lambda value: request_rows.append(dict(
                                    error_code=value.get('error_code'),
                                    ik_response_success=bool(value['ik_success']),
                                    state_valid=(True if value['accepted'] or value['reason'] == 'duplicate_solution'
                                                 else False if value['reason'] == 'collision_or_state_invalid'
                                                 else None),
                                    reason=value['reason'], client_wall_ms=float(value['duration_ms']),
                                    solution=None if value.get('solution') is None else
                                    np.asarray(value['solution']).tolist())))
            ended_ns = time.monotonic_ns()
            joints = solutions[0] if solutions else None
            evaluations = []
            for association in row['associations']:
                rejected = None
                outbound_valid = inbound_valid = None
                path_ms = 0.
                if joints is not None:
                    stage = association['degradation_stage']
                    margin = float(np.min(1-np.abs(joints)/LIMITS))
                    if (np.max(np.abs(joints-seed)) > (2., 2.6, 3.)[stage] or
                            margin < (.10, .05, .02)[stage]):
                        rejected = 'view_degradation_limit'
                    else:
                        camera = base_tf(row['site'], row['height']) @ self.fk(joints) @ self.flange_camera
                        rejected = self.world.visible(np.asarray(association['marker_world']), camera,
                                                      self.intrinsics, self.shape)
                    if rejected is None:
                        tick = time.perf_counter()
                        outbound = self.plan(seed, self.joints_goal(joints), .55)
                        outbound_valid = outbound is not None and self.audit(
                            np.vstack([seed, self.trajectory_q(outbound)]))
                        if outbound_valid:
                            inbound = self.plan(joints, self.joints_goal(seed), .55)
                            inbound_valid = inbound is not None and self.audit(
                                np.vstack([joints, self.trajectory_q(inbound)]))
                        else:
                            inbound_valid = False
                        path_ms = (time.perf_counter()-tick)*1000
                evaluations.append(dict(**{k: association[k] for k in
                                          ('strategy', 'candidate_id', 'rank', 'marker_id',
                                           'degradation_stage')},
                                        view_rejection=rejected,
                                        outbound_path_valid=outbound_valid,
                                        inbound_path_valid=inbound_valid,
                                        path_plan_wall_ms=path_ms))
            summary['randomized_request_order'].append(fingerprint)
            summary['results'].append(dict(
                request_order=order, repeat=repeat, input_fingerprint=fingerprint,
                request_input=row['request_input'], planning_scene_context=row['scene_context'],
                request_started_monotonic_ns=started_ns, request_ended_monotonic_ns=ended_ns,
                request_wall_ms=(ended_ns-started_ns)/1e6,
                ik_response=request_rows[0] if request_rows else None,
                candidate_evaluations=evaluations))
        summary['elapsed_wall_s'] = (time.monotonic_ns()-started_all)/1e9
        summary['actual_ik_requests'] = len(summary['results'])
        summary['candidate_evaluation_count'] = sum(
            len(row['candidate_evaluations']) for row in summary['results'])
        summary['moveit_planning_calls'] = self.stats.get('planning_calls', 0)
        summary['aggregates'] = {}
        for strategy in ('G', 'B-old', 'B-new'):
            evaluations = [(request, evaluation)
                           for request in summary['results']
                           for evaluation in request['candidate_evaluations']
                           if evaluation['strategy'] == strategy]
            summary['aggregates'][strategy] = dict(
                candidate_evaluations=len(evaluations),
                ik_success=sum(bool(request['ik_response']['ik_response_success'])
                               for request, _ in evaluations),
                state_valid=sum(request['ik_response']['state_valid'] is True
                                for request, _ in evaluations),
                degradation_pass=sum(evaluation['view_rejection'] is None
                                     for _, evaluation in evaluations),
                outbound_path_valid=sum(evaluation['outbound_path_valid'] is True
                                        for _, evaluation in evaluations),
                inbound_path_valid=sum(evaluation['inbound_path_valid'] is True
                                       for _, evaluation in evaluations))
        by_input = {}
        for row in summary['results']:
            by_input.setdefault(row['input_fingerprint'], []).append(row)
        summary['repeat_disagreements'] = [dict(
            input_fingerprint=fingerprint,
            ik_signatures=[(row['ik_response']['ik_response_success'],
                            row['ik_response']['error_code'], row['ik_response']['state_valid'])
                           for row in rows])
            for fingerprint, rows in by_input.items()
            if len({(row['ik_response']['ik_response_success'], row['ik_response']['error_code'],
                     row['ik_response']['state_valid']) for row in rows}) > 1]
        self.write('candidate_pool_repeatability.json', summary)
        return summary

    def run_origin_scan_only(self):
        """只在原点执行与正式运行相同的D455/PnP初始观测。"""
        self.until(lambda: self.base is not None, 10)
        if not np.all(np.abs(self.base[:3]) < [.006, .006, .012]):
            raise RuntimeError('base_must_start_at_origin_for_scan_only')
        self.sync_scene(self.base[:3], self.base[3])
        self.transit(self.home)
        self.until(lambda: self.tf.can_transform('Link6', 'camera_color_optical_frame', Time()), 5)
        self.flange_camera = matrix(self.tf.lookup_transform(
            'Link6', 'camera_color_optical_frame', Time()).transform)
        self.camera_flange = np.linalg.inv(self.flange_camera)
        try:
            self.scan_origin()
        finally:
            self.write('origin_scan_summary.json', dict(
                initial_base_position_m=self.base[:3].tolist(),
                observed_ids=self.report.get('origin_ids', []),
                best_group=self.report.get('origin_pnp_best_group'),
                scan_metrics=self.report.get('origin_scan_metrics', {})))

    def run(self):
        run_started = time.monotonic()
        try:
            self.until(lambda: self.base is not None, 10)
            if not np.all(np.abs(self.base[:3]) < [.006, .006, .012]) or not BASE_HEIGHT_OFFSET <= self.base[3] <= BASE_HEIGHT_MAX:
                raise RuntimeError('base_must_start_at_origin')
            if self.world.occupied(self.base[:3], self.base[3]):
                raise RuntimeError('origin_transport_footprint_occupied')
            self.sync_scene(self.base[:3], self.base[3])
            self.transit(self.home)
            self.until(lambda: self.tf.can_transform('Link6', 'camera_color_optical_frame', Time()), 5)
            self.flange_camera = matrix(self.tf.lookup_transform('Link6', 'camera_color_optical_frame', Time()).transform)
            self.camera_flange = np.linalg.inv(self.flange_camera)
            self.write('hand_eye.json', dict(Link6_from_camera_optical=self.flange_camera,
                camera_roll_deg=list(CAMERA_ROLL_DEG),
                camera_roll_mode='camera_optical_axis_local'))
            if self.args.multi_station:
                self.report['failure_stage'] = 'origin_scan'
                self.report['initial_base_pose'] = self.base.copy()
            self.scan_origin()
            start = self.base.copy()
            if self.args.multi_station:
                self.run_stations(start)
            else:
                selection = self.select_station(start)
                self.sync_scene(start[:3], start[3])
                initial_height = float(selection['arm_views'][sorted(selection['arm_views'])[0]]['base_height_m'])
                actual = self.drive(selection['base_path'][:, :3], initial_height)
                self.confirm(selection, actual)
            self.report['arm_home_confirmed'] = self.arrived_home()
            self.report['success'] = len(self.report['photos']) == self.args.count and self.report['arm_home_confirmed']
        except Exception as exc:
            self.report['failure'] = str(exc)
            self.event('failed', reason=str(exc))
            raise
        finally:
            if self.base_samples:
                samples = np.array(self.base_samples)
                self.report['measured_base_cost'] = path_cost(samples[:, 1:])
                self.report['base_duration_sim_s'] = samples[-1, 0]-samples[0, 0]
            if self.arm_samples:
                samples = np.array(self.arm_samples)
                delta = np.abs(np.diff(samples[:, 1:], axis=0))
                self.report['measured_arm_joint_travel_rad'] = delta.sum(axis=0)
                self.report['measured_arm_total_joint_travel_rad'] = delta.sum()
            if self.capture_candidate_pool:
                capture = dict(
                    schema=1,
                    scope='当前仿真在线生成候选的冻结快照；不含未访问的动态场景分支',
                    candidate_maps=self.candidate_map_provenance,
                    active_map=str(self.args.map_data.resolve()),
                    optimization_config=str(self.args.optimization_config.resolve()),
                    collision_map_sha256=hashlib.sha256(self.args.collision_map.read_bytes()).hexdigest(),
                    generation_events=self.candidate_generation,
                    candidates=list(self.candidate_pool.values()))
                pool_hash = hashlib.sha256()
                for section in ('candidate_maps', 'active_map', 'optimization_config',
                                'collision_map_sha256', 'generation_events',
                                'candidates'):
                    value = capture[section]
                    if section in ('generation_events', 'candidates'):
                        for row in value:
                            pool_hash.update(json.dumps(
                                row, default=plain, sort_keys=True,
                                separators=(',', ':')).encode())
                            pool_hash.update(b'\n')
                    else:
                        pool_hash.update(json.dumps(
                            value, default=plain, sort_keys=True,
                            separators=(',', ':')).encode())
                        pool_hash.update(b'\n')
                with gzip.open(self.out/'candidate_pool.json.gz', 'wt', encoding='utf-8',
                               compresslevel=2) as stream:
                    # 数组名独占一行；每条记录紧凑存储，重放不解压整份文件到内存。
                    stream.write('{\n')
                    for index, (key, value) in enumerate(capture.items()):
                        if index:
                            stream.write(',\n')
                        stream.write(json.dumps(key) + ': ')
                        if key in ('generation_events', 'candidates'):
                            stream.write('[\n')
                            for row_index, row in enumerate(value):
                                if row_index:
                                    stream.write(',\n')
                                stream.write(json.dumps(row, default=plain, separators=(',', ':')))
                            stream.write('\n]')
                        else:
                            stream.write(json.dumps(value, default=plain, separators=(',', ':')))
                    stream.write('\n}\n')
                self.report['candidate_pool_summary'] = dict(
                    candidate_count=len(self.candidate_pool),
                    generation_event_count=len(self.candidate_generation),
                    content_sha256=pool_hash.hexdigest(),
                    file='candidate_pool.json.gz')
            self.write('base_feedback.json', self.base_samples)
            self.write('arm_feedback.json', self.arm_samples)
            self.report['end_to_end_wall_s'] = time.monotonic() - run_started
            self.report['experiment_metadata'] = dict(
                code_file=str(Path(__file__).resolve()),
                code_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
                robot_model_sha256=self.robot_model_sha256,
                collision_map_sha256=self.collision_map_sha256,
                configuration=str(self.args.optimization_config.resolve()),
                configuration_sha256=hashlib.sha256(self.args.optimization_config.read_bytes()).hexdigest(),
                map_directory=str(self.args.map_data.resolve()),
                map_manifest_sha256=hashlib.sha256((self.args.map_data/'manifest.json').read_bytes()).hexdigest(),
                git_revision=subprocess.run(['git', '-C', str(ROOT), 'rev-parse', 'HEAD'],
                    check=True, capture_output=True, text=True).stdout.strip(),
                simulation_only=True)
            self.report['rejection_counts'] = self.reasons
            self.report['search_statistics'] = self.stats
            self.report['ik_request_summary'] = self.ik_request_summary()
            self.report['candidate_pipeline_counts'] = self.candidate_pipeline_counts()
            if self.optimization.get('request_jsonl', True):
                (self.out/'ik_requests.jsonl').write_text(''.join(
                    json.dumps(record, default=plain)+'\n' for record in self.ik_records))
            self.write('summary.json', self.report)

    def candidate_pipeline_counts(self):
        """新增候选到选中各阶段计数，不改变历史 summary 字段含义。"""
        candidates = {}
        for record in self.ik_records:
            candidate_id = record.get('view_candidate_id')
            if candidate_id is None:
                continue
            candidates.setdefault(candidate_id, []).append(record)
        rejected = Counter()
        exact_requests = Counter()
        for records in candidates.values():
            result = records[0].get('prefilter_result', '')
            if result.startswith('rejected:'):
                rejected[result.split(':', 1)[1]] += 1
            for record in records:
                if record.get('seed_rank') is None or record.get('cache_hit') or record.get('sent') is False:
                    continue
                request_key = (
                    record.get('station'), record.get('base_height_m'),
                    json.dumps(plain(record.get('tcp_target_pose')), sort_keys=True),
                    json.dumps(plain(record.get('seed')), sort_keys=True), record.get('timeout_s'))
                exact_requests[request_key] += 1
        requested = [records for records in candidates.values()
                     if any(record.get('seed_rank') is not None for record in records)]
        return dict(
            generated_geometry_candidates=int(self.stats.get('candidate_count', 0)),
            prefilter_rejected_by_rule=dict(rejected),
            entered_ik_candidate_count=len(requested),
            logical_ik_requests=sum(record.get('seed_rank') is not None for record in self.ik_records),
            real_service_request_count=sum(record.get('seed_rank') is not None and
                                           not record.get('cache_hit') for record in self.ik_records),
            exact_duplicate_request_count=sum(count - 1 for count in exact_requests.values()
                                              if count > 1),
            exact_duplicate_request_scope='同一运行、站位编号、高度、TCP目标、Seed和timeout；avoid_collisions固定为true',
            cache_hit_count=sum(bool(record.get('cache_hit')) for record in self.ik_records),
            successful_cache_hit_count=sum(bool(record.get('cache_hit')) and
                                           bool(record.get('ik_success')) for record in self.ik_records),
            rejected_cache_hit_count=sum(bool(record.get('cache_hit')) and
                                         not bool(record.get('ik_success')) for record in self.ik_records),
            ik_success_count=sum(bool(record.get('ik_success')) for record in self.ik_records
                                 if record.get('seed_rank') is not None and not record.get('cache_hit') and record.get('sent') is not False),
            collision_valid_count=sum(record.get('collision_valid') is True for record in self.ik_records),
            entered_path_check_count=sum(record.get('path_valid') is not None for record in self.ik_records),
            selected_candidate_count=len({record.get('view_candidate_id') for record in self.ik_records
                                          if record.get('selected')}))

    def record_ik(self, entry):
        self.ik_records.append(entry)

    def ik_request_summary(self):
        by_roll = {}
        by_seed = {}
        prefilter_rejections = Counter()
        for record in self.ik_records:
            roll = str(record.get('camera_roll_deg'))
            group = by_roll.setdefault(roll, dict(candidates=0, requests=0, ik_successes=0,
                                                  collision_valid=0, selected=0, total_ms=0.,
                                                  successful_ms=0., failed_ms=0.,
                                                  prefilter_rejections={},
                                                  candidate_ids=set(), selected_candidate_ids=set()))
            candidate_id = record.get('view_candidate_id')
            if candidate_id is not None:
                group['candidate_ids'].add(candidate_id)
                if record.get('selected'):
                    group['selected_candidate_ids'].add(candidate_id)
            rejection = record.get('prefilter_result', '')
            if rejection.startswith('rejected:'):
                reason = rejection.split(':', 1)[1]
                group['prefilter_rejections'][reason] = (
                    group['prefilter_rejections'].get(reason, 0) + 1)
                prefilter_rejections[reason] += 1
            if record.get('seed_rank') is None or record.get('cache_hit') or record.get('sent') is False:
                continue
            group['requests'] += 1
            successful = bool(record.get('ik_success'))
            group['ik_successes'] += int(successful)
            group['collision_valid'] += int(record.get('collision_valid') is True)
            duration = float(record.get('ik_duration_ms', 0.))
            group['total_ms'] += duration
            group['successful_ms' if successful else 'failed_ms'] += duration
            seed_key = f"{record.get('seed_source')}:{record.get('seed_rank')}"
            seed_group = by_seed.setdefault(seed_key, dict(requests=0, successes=0, total_ms=0.))
            seed_group['requests'] += 1
            seed_group['successes'] += int(successful)
            seed_group['total_ms'] += duration
        for group in by_roll.values():
            group['candidates'] = len(group.pop('candidate_ids'))
            group['selected'] = len(group.pop('selected_candidate_ids'))
            requests = group['requests']
            successes = group['ik_successes']
            group['ik_success_rate'] = successes / requests if requests else None
            group['mean_success_ms'] = group['successful_ms'] / successes if successes else None
            failures = requests - successes
            group['mean_failure_ms'] = group['failed_ms'] / failures if failures else None
        for group in by_seed.values():
            group['success_rate'] = group['successes'] / group['requests'] if group['requests'] else None
        request_count = sum(record.get('seed_rank') is not None and not record.get('cache_hit') and record.get('sent') is not False
                            for record in self.ik_records)
        cache_hits = sum(bool(record.get('cache_hit')) for record in self.ik_records)
        total_ik_ms = sum(float(record.get('ik_duration_ms', 0.)) for record in self.ik_records
                          if record.get('seed_rank') is not None and not record.get('cache_hit') and record.get('sent') is not False)
        return dict(candidate_records=len(self.ik_records), by_camera_roll=by_roll,
                    by_seed_source_and_rank=by_seed,
                    prefilter_rejections=prefilter_rejections,
                    selected_rolls=[record.get('camera_roll_deg') for record in self.ik_records
                                    if record.get('selected') and record.get('seed_rank') is not None],
                    requests=request_count, cache_hits=cache_hits, total_ik_ms=total_ik_ms)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--collision-map', required=True, type=Path)
    parser.add_argument('--map-data', required=True, type=Path)
    parser.add_argument('--optimization-config', type=Path,
                        default=ROOT/'config/mobile_ik_baseline.json')
    parser.add_argument('--count', type=int, required=True)
    add_depth_recording_argument(parser)
    parser.add_argument('--multi-station', action='store_true', help='仅仿真：启用多站连续巡检')
    parser.add_argument('--scan-only', action='store_true',
                        help='只执行原点D455/PnP初始扫描，不运行站位选择或巡检')
    parser.add_argument('--station-budget', type=int, default=18)
    parser.add_argument('--max-views', type=int, default=150,
                        help='每个实机视点降级阶段最多检查的几何候选数')
    parser.add_argument('--view-budget', type=float, default=12.)
    parser.add_argument('--speed-percent', type=int, default=40)
    parser.add_argument('--capture-candidate-pool', action='store_true',
                        help='额外冻结生成的候选和旧/新图提名线索，仅用于仿真实验')
    parser.add_argument('--candidate-old-map', type=Path,
                        default=ROOT/'data/reachability/mobile-rm65-20261118')
    parser.add_argument('--candidate-new-map', type=Path,
                        default=ROOT/'data/reachability/mobile-rm65-1p5m-20261120')
    parser.add_argument('--candidate-pool-ik', type=Path,
                        help='仅回放冻结池并调用实际 IK/路径服务，不执行移动巡检')
    parser.add_argument('--selected-station-data', type=Path,
                        help='冻结候选生成运行的 selected_station.json')
    parser.add_argument('--candidate-pool-station', type=int, default=1)
    parser.add_argument('--candidate-pool-target', type=int,
                        help='可选：仅测试一个目标 ID，做真实 IK 代表性消融')
    parser.add_argument('--candidate-pool-top-k', type=int, default=2)
    parser.add_argument('--candidate-strategies', default='G,B-old,B-new,S-old,S-new,BS-old,BS-new',
                        help='冻结视点池下要运行的策略逗号列表')
    parser.add_argument('--candidate-nomination-replay', action='store_true',
                        help='使用冻结反查结果单独比较三种站位提名来源')
    parser.add_argument('--candidate-repeatability', action='store_true',
                        help='随机交错重复 G/B-old/B-new 冻结池 IK 请求')
    parser.add_argument('--candidate-repeat-count', type=int, default=3)
    parser.add_argument('--candidate-repeat-seed', type=int, default=20261201)
    parser.add_argument('--candidate-unique-station-replay', action='store_true',
                        help='对新图独有有效站位及共享站位对照做相同下游精查')
    args = parser.parse_args()
    if args.multi_station:
        if args.count < 1 or args.scan_only or args.capture_candidate_pool or args.candidate_pool_ik:
            parser.error('invalid multi-station mode combination or target count')
    elif args.scan_only and args.count < 1:
        parser.error('--count must be positive in scan-only mode')
    elif not args.scan_only and args.count not in (4, 5):
        parser.error('--count must be 4 or 5 in single-station mode')
    if not 1 <= args.speed_percent <= 100 or min(args.station_budget, args.max_views, args.view_budget) <= 0:
        parser.error('invalid mobile inspection limits')
    if args.candidate_pool_ik and not args.selected_station_data:
        parser.error('--candidate-pool-ik requires --selected-station-data')
    if args.candidate_nomination_replay and not args.candidate_pool_ik:
        parser.error('--candidate-nomination-replay requires --candidate-pool-ik')
    if args.candidate_unique_station_replay and not args.candidate_nomination_replay:
        parser.error('--candidate-unique-station-replay requires --candidate-nomination-replay')
    if args.candidate_repeatability and not args.candidate_pool_ik:
        parser.error('--candidate-repeatability requires --candidate-pool-ik')
    if args.candidate_repeat_count < 2:
        parser.error('--candidate-repeat-count must be at least 2')
    allowed_candidate_strategies = {'G', 'B-old', 'B-new', 'S-old', 'S-new', 'BS-old', 'BS-new'}
    args.candidate_strategies = [value for value in args.candidate_strategies.split(',') if value]
    if not args.candidate_strategies or not set(args.candidate_strategies) <= allowed_candidate_strategies:
        parser.error('--candidate-strategies contains an unknown or empty strategy list')
    if args.candidate_pool_top_k < 1 or args.candidate_pool_station < 1:
        parser.error('candidate pool station and top-k must be positive')
    args.modes = ('map_moveit',)
    args.planner_id = json.loads((ROOT/'config/inspection_planning.json').read_text())['planner_id']
    rclpy.init()
    app = None
    try:
        if args.multi_station:
            from mobile_multistation import MultiStationInspection
            app = MultiStationInspection(args)
        else:
            app = MobileInspection(args)
        if args.scan_only:
            app.run_origin_scan_only()
            finish_depth_recording(app.out, args.depth_recording, len(app.known) == args.count)
            return 0
        if args.candidate_pool_ik:
            result = (app.run_candidate_pool_repeatability() if args.candidate_repeatability else
                      app.run_candidate_pool_ik_ablation())
            print(json.dumps(result.get('strategies', result.get('aggregates', {})),
                             ensure_ascii=False, indent=2))
            return 0
        app.run()
        finish_depth_recording(app.out, args.depth_recording, app.report['success'])
        return 0 if app.report['success'] else 2
    finally:
        if app is not None:
            app.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
