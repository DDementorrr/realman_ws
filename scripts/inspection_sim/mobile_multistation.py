"""多站基线：以视觉观测提名候选，用实际路径验证分配。"""
import time

import numpy as np

from mobile_geometry import path_cost
from run_mobile_inspection import MobileInspection, TARGET_KEEPOUT_MIN
from run_inspection import errors
from score_mobile_cases import compare_camera_feedback
from visual_recovery_geometry import (ARRIVAL_BUDGET_S, MIN_CENTER_SHIFT_M,
                                      alternate_centers, visibility)
from inspection_pkg.station_work import StationFeedback, StationMove, StationResult, transfer


class GazeboStationBackend:
    def __init__(self, inspection):
        self.inspection = inspection

    def travel(self, request, deadline, cancelled):
        app = self.inspection
        path = np.asarray(request.path)
        try:
            app.drive(path[:, :3], float(path[-1, 3]), deadline=deadline, cancelled=cancelled)
            # 占地复核会暂时占用单线程回调；不能把其前一帧当成到站交接反馈。
            stamp_before = app.base_stamp
            def fresh_base_feedback():
                source_age = app.node.get_clock().now().nanoseconds / 1e9 - app.base_stamp
                return app.base_stamp > stamp_before and -.05 <= source_age <= .30
            app.until(lambda: cancelled() or fresh_base_feedback(),
                      min(2., max(0., deadline-time.monotonic())))
            if cancelled():
                return StationResult('cancelled')
        except RuntimeError as exc:
            if cancelled():
                return StationResult('cancelled', detail=str(exc))
            if time.monotonic() > deadline:
                return StationResult('timeout', detail=str(exc))
            return StationResult('not_at_station', detail=str(exc))
        # drive 已核对 action、停稳窗口、实测位置和运输碰撞。
        return StationResult('arrived', StationFeedback(tuple(app.base), app.base_received_wall, True, 'gazebo'))

    def stop(self):
        # 没有在途目标时不发新轨迹；drive 在中断时直接取消其在途 action。
        return StationResult('stopped')


def nomination_groups(observed):
    # 邻近目标只用于提名；分配由可见性、逆解和连续路径决定。
    groups = []
    pending = set(observed)
    while pending:
        group = [min(pending)]
        pending.remove(group[0])
        for mid in group:
            xy = observed[mid]['marker_world'][:2, 3]
            nearby = sorted(other for other in pending if
                            np.linalg.norm(observed[other]['marker_world'][:2, 3] - xy) <= .85)
            group.extend(nearby)
            pending.difference_update(nearby)
        groups.append(group)
    return groups


class MultiStationInspection(MobileInspection):
    def arm_segment(self, phase, label, start, goal, *, execute=False, required=True):
        # MoveIt 可能拒绝某次采样出的中间关节态。重新求路径，仍逐段审计。
        max_attempts = 3 if execute else 1
        for attempt in range(1, max_attempts + 1):
            tick = time.monotonic()
            trajectory = self.plan(start, self.joints_goal(goal), 5.)
            accepted = self.path_evidence(phase, label, start, trajectory, tick, attempt=attempt)
            if accepted:
                if execute:
                    self.execute_segment(label, trajectory)
                return accepted
        if execute and required:
            raise RuntimeError(f'continuous_arm_path_failed:{label}')
        return None

    def path_evidence(self, phase, label, start, trajectory, tick, *, attempt=1):
        qs = None if trajectory is None else self.trajectory_q(trajectory)
        valid = bool(qs is not None and np.max(np.abs(qs[0] - start)) <= .015
                     and self.audit(np.vstack([start, qs])))
        segment = dict(path_phase=phase, label=label, attempt=attempt, accepted=valid, start_q=start,
                       planning_and_audit_wall_s=time.monotonic() - tick)
        if valid:
            last = trajectory.joint_trajectory.points[-1].time_from_start
            segment.update(q_path=qs, duration_s=last.sec + last.nanosec * 1e-9,
                           joint_travel_rad=np.abs(np.diff(qs, axis=0)).sum())
        self.event('multistation_arm_path', **segment)
        return segment if valid else None

    def execute_segment(self, label, trajectory):
        tick = time.monotonic()
        self.run_trajectory(trajectory)
        self.event('multistation_arm_execution', label=label, wall_s=time.monotonic() - tick,
                   actual_q=self.q())

    def base_leg(self, start, site, height):
        tick = time.monotonic()
        self.world.height = float(start[3])
        path = self.world.path(start[:3], site)
        if path is not None:
            path = np.array([np.r_[point, start[3] if i < len(path)-1 else height]
                             for i, point in enumerate(path)])
            if any(not self.world.segment_free(a, b) for a, b in zip(path[:-1], path[1:])):
                path = None
        self.event('multistation_base_path', start=start, site=site, height=height,
                   accepted=path is not None, wall_s=time.monotonic()-tick, path=path)
        return path

    def plan_multistation(self, start):
        observed = self.known
        pending = set(observed)
        views = {mid: list(self.view_tiers(obs)) for mid, obs in observed.items()}
        stations = []
        self.write('multistation_plan.json', dict(start=start, stations=stations))
        while pending:
            self.station = len(stations) + 1
            groups = nomination_groups({mid: observed[mid] for mid in pending})
            groups.sort(key=lambda group: min(np.linalg.norm(
                observed[mid]['marker_world'][:2, 3] - start[:2]) for mid in group))
            selected = None
            for group in groups:
                self.world.height = float(start[3])
                self.known = {mid: observed[mid] for mid in group}
                try:
                    ranked = self.sites(start, {mid: views[mid] for mid in group})
                finally:
                    self.known = observed
                best = None
                for candidate in ranked[:self.args.station_budget]:
                    site, height = candidate['pose'], float(candidate['height_hint_m'])
                    distances = {mid: float(np.linalg.norm(site[:2] - obs['marker_world'][:2, 3]))
                                 for mid, obs in observed.items()}
                    if min(distances.values()) < TARGET_KEEPOUT_MIN:
                        continue
                    path = self.base_leg(start, site, height)
                    if path is None:
                        continue
                    self.sync_scene(site, height)
                    if not self.valid(self.home):
                        self.reject('multistation_plan', 'transport_home_in_collision', site=site, height=height)
                        continue
                    # 先走提名邻域；也检查其它可能够得着的目标，不把分组当成硬分配。
                    nearby = sorted((mid for mid in pending if mid not in group and distances[mid] <= 1.5),
                                    key=distances.get)
                    order = sorted(group, key=distances.get) + nearby
                    current = self.home.copy()
                    arm_views, segments = {}, []
                    previous = 'transport'
                    for mid in order:
                        label = f'station{self.station}:{previous}->{mid}'
                        tick = time.monotonic()
                        view, trajectory = self.choose_view(mid, views[mid], site, current,
                            stage='multistation_plan', current_height=height, fixed_height=True,
                            station_source=candidate['source'])
                        segment = self.path_evidence('planning', label, current, trajectory, tick)
                        if segment is None:
                            continue
                        arm_views[mid] = view
                        segments.append(segment)
                        current = view['q']
                        previous = mid
                    if not arm_views:
                        continue
                    retreat = self.arm_segment('planning', f'station{self.station}:{previous}->transport',
                                               current, self.home)
                    if retreat is None:
                        continue
                    if best is None or len(arm_views) > len(best['target_order']):
                        best = dict(candidate, index=self.station, base_path=path, base_cost=path_cost(path),
                                    target_order=list(arm_views), arm_views=arm_views,
                                    arm_segments=segments + [retreat], transport_q=self.home.copy())
                    if set(group).issubset(arm_views):
                        break
                if best is not None:
                    selected = best
                    break
            if selected is None:
                raise RuntimeError(f'no_station_with_continuous_path_for_remaining:{sorted(pending)}')
            stations.append(selected)
            pending.difference_update(selected['target_order'])
            start = selected['base_path'][-1]
            self.write('multistation_plan.json', dict(start=self.report['initial_base_pose'], stations=stations,
                                                     unassigned_ids=sorted(pending)))
        if self.optimization.get('station_visit_order') == 'greedy_trajectory_time':
            from compare_station_orders import order_live_plan
            stations = order_live_plan(self, stations)
            self.write('multistation_plan.json', dict(start=self.report['initial_base_pose'], stations=stations,
                                                     unassigned_ids=[], order_policy='greedy_trajectory_time'))
        return stations

    def probe_target(self, number, mid, previous, scout, actual):
        label = f'station{number}:{previous}->probe_{mid}'
        self.event('arrival_probe_started', mid, station=number, previous=previous)
        if not self.arm_segment('execution', label, self.q(), scout['q'], execute=True, required=False):
            # 原点估计只用来找新的探测视点。拍摄仍必须以到站 D455/PnP 复测为准。
            tick = time.monotonic()
            current = self.q()
            views = list(self.view_tiers(self.known[mid]))
            _, trajectory = self.choose_view(mid, views, actual[:3], current,
                stage='multistation_probe_replan', current_height=float(actual[3]), fixed_height=True)
            label += '_replanned'
            if self.path_evidence('execution', label, current, trajectory, tick) is None:
                raise RuntimeError(f'arrival_probe_has_no_continuous_path:{mid}')
            self.execute_segment(label, trajectory)
        self.spin(.25)
        online = dict(self.known)
        first_frames = []
        for _ in range(3):
            fresh, frame = self.observation()
            first_frames.append(dict(stamp_s=frame['stamp_s'], depth_stamp_s=frame['depth_stamp_s'],
                                     joint_stamp_s=frame['joint_stamp_s'],
                                     vision_stages=frame['vision_stages'], observed_ids=sorted(fresh)))
            online.update(fresh)
            if mid in fresh:
                self.event('arrival_probe_window', mid, station=number, passed=True,
                           frames=first_frames, observed_ids=sorted(fresh))
                return fresh, frame
        self.save_frame(self.out/f'id{mid}_arrival_probe_rejected', frame)
        self.event('arrival_probe_window', mid, station=number, passed=False,
                   frames=first_frames, observed_ids=sorted(fresh))
        policy = self.optimization.get('arrival_visual_recovery')
        if policy:
            result = self.recover_arrival(number, mid, label, actual, online, frame, policy)
            if result is not None:
                return result
        raise RuntimeError(f'arrival_d455_remeasurement_missing:{mid}')

    def recover_arrival(self, number, mid, label, actual, observed, frame, policy):
        tick = time.monotonic()
        self.recovery_deadline = tick + ARRIVAL_BUDGET_S
        path = self.out/f'id{mid}_arrival_recovery.json'
        attempts = []
        result = dict(policy=policy, actual_base_pose=actual, budget_s=ARRIVAL_BUDGET_S,
                      attempts=attempts, outcome='no_qualifying_fresh_frame')
        camera = frame['world_from_base_at_image'] @ frame['Tbc']
        intrinsics, distortion, shape = frame['K'], frame['D'], frame['depth'].shape
        last_center = camera[:3, 3]
        try:
            result['start_q'] = self.q()
            result['initial_frame_stamp_s'] = frame['stamp_s']
            result['initial_estimate'] = visibility(mid, observed, camera, intrinsics, distortion, shape)
            result['observation_context'] = observed
            candidates = alternate_centers(self.view_tiers(observed[mid]), mid, observed, camera,
                                            intrinsics, distortion, shape, policy,
                                            deadline=self.recovery_deadline)
            if not candidates:
                result['outcome'] = 'no_alternate_center'
            for index, candidate in enumerate(candidates, 1):
                attempt = dict(index=index, center_world=candidate['center_world'],
                               estimated_visibility=candidate['estimate'], outcome='no_audited_path')
                attempts.append(attempt)
                self.check_recovery_base(mid, actual)
                current = self.q()
                started = time.monotonic()
                selected, trajectory = self.choose_view(mid, candidate['views'], actual[:3], current,
                    stage=f'multistation_alternate_probe_{index}', current_height=float(actual[3]),
                    fixed_height=True)
                path_label = f'{label}_alternate_{index}'
                segment = self.path_evidence('execution', path_label, current, trajectory, started)
                if segment is None:
                    continue
                attempt.update(view=selected, audited_path=segment)
                attempt['selected_projection'] = visibility(mid, observed, selected['camera_world'],
                                                             intrinsics, distortion, shape)
                self.check_recovery_base(mid, actual)
                self.execute_segment(path_label, trajectory)
                self.spin(.25)
                attempt.update(outcome='not_decoded_or_not_validated', frames=[])
                for sample in range(1, 4):
                    fresh, frame = self.observation(wait_timeout=1.5)
                    self.check_recovery_base(mid, actual)
                    actual_camera = frame['world_from_base_at_image'] @ frame['Tbc']
                    offset = float(np.linalg.norm(actual_camera[:3, 3] - last_center))
                    if offset <= MIN_CENTER_SHIFT_M:
                        raise RuntimeError('arrival_recovery_camera_center_not_distinct')
                    stem = f'id{mid}_alternate_probe_{index}_{sample}'
                    self.save_frame(self.out/stem, frame, fresh.get(mid))
                    attempt['frames'].append(dict(stem=stem, stamp_s=frame['stamp_s'],
                        observed_ids=sorted(fresh), center_shift_m=offset,
                        measured_camera_projection=visibility(
                            mid, observed, actual_camera, frame['K'], frame['D'], frame['depth'].shape)))
                    if mid in fresh:
                        result['outcome'] = attempt['outcome'] = 'fresh_target_observed'
                        return fresh, frame
                last_center = actual_camera[:3, 3]
        except RuntimeError as exc:
            result['outcome'] = str(exc)
            raise
        finally:
            del self.recovery_deadline
            result['extra_wall_s'] = time.monotonic() - tick
            self.write(path.name, result)
            self.event('arrival_visual_recovery', mid, station=number, evidence=path.name,
                       outcome=result['outcome'], extra_wall_s=result['extra_wall_s'])
        return None

    def check_recovery_base(self, mid, actual):
        if (time.monotonic() - self.base_received_wall >= .5
                or not np.all(np.abs(self.base - actual) < [.006, .006, .012, .006])):
            raise RuntimeError(f'base_feedback_not_stable_during_recovery:{mid}')

    def capture_target(self, number, mid, previous, measured, measurement_stamp, actual, record):
        # 一次画面没识别到不代表视点失效；在同一视点等几帧，再换不同几何。
        views = list(self.view_tiers(measured))
        for attempt in range(1, 5):
            record.update(stage='target_confirmation', view_attempt=attempt)
            current = self.q()
            tick = time.monotonic()
            final, trajectory = self.choose_view(mid, views, actual[:3], current,
                stage='multistation_arrival', current_height=float(actual[3]), fixed_height=True)
            label = f'station{number}:{previous}[{attempt}]->confirmed_{mid}'
            if self.path_evidence('execution', label, current, trajectory, tick) is None:
                raise RuntimeError(f'arrival_continuous_view_not_confirmed:{mid}')
            record['stage'] = 'capture'
            self.execute_segment(label, trajectory)
            self.spin(.25)
            capture_started = time.monotonic()
            for _ in range(3):
                found, frame = self.observation()
                if not np.all(np.abs(self.base-actual) < [.006, .006, .012, .006]):
                    raise RuntimeError(f'base_moved_during_capture:{mid}')
                if mid in found and compare_camera_feedback(final, {'observation': found[mid]})[0]:
                    self.event('station_capture_window', mid, station=number, attempt=attempt, passed=True,
                               wall_s=time.monotonic()-capture_started)
                    return final, found, frame
            self.event('station_capture_window', mid, station=number, attempt=attempt, passed=False,
                       wall_s=time.monotonic()-capture_started)
            self.save_frame(self.out/f'id{mid}_capture_rejected_{attempt}', frame, found.get(mid))
            self.event('multistation_capture_retry', mid, attempt=attempt, observed_ids=sorted(found),
                       confirmed_view=final, measurement_stamp_s=measurement_stamp)
            # 不在同一失败相机位置只换滚转角；其余视点仍用原有规则验算。
            failed_position = np.asarray(final['camera'][:3, 3])
            views = [view for view in views
                     if np.linalg.norm(view['camera'][:3, 3] - failed_position) > .02]
            previous = f'view_{mid}'
        raise RuntimeError(f'capture_no_fresh_valid_marker_at_checked_views:{mid}')

    def execute_station(self, station, record, remaining):
        number = station['index']
        self.station = number
        tick = time.monotonic()
        start = self.base.copy()
        height = station['height_hint_m']
        path = self.base_leg(start, station['pose'], height)
        if path is None:
            raise RuntimeError(f'actual_base_path_unavailable:{number}')
        record.update(base_start=start, driven_path=path, base_path_cost=path_cost(path))
        self.write('multistation_execution.json', self.report['stations'])
        self.sync_scene(start[:3], start[3])
        request = StationMove(number, tuple(tuple(map(float, point)) for point in path))
        self.event('station_departure_requested', station=number, world_path=request.path, frame=request.frame)
        result = transfer(request, GazeboStationBackend(self), transport_ready=self.arrived_home(),
                          clock=time.monotonic, timeout=180.)
        self.event('station_base_result', station=number, state=result.state, detail=result.detail,
                   measured_pose=result.feedback.pose if result.feedback else None)
        if result.state != 'arrived':
            raise RuntimeError(f'station_transfer_{result.state}:{result.detail}')
        actual = np.asarray(result.feedback.pose)
        record.update(actual_pose=actual, base_leg_wall_s=time.monotonic() - tick)
        self.report['base_arrived'] = True
        self.event('multistation_arrived', station=number, actual=actual)
        self.sync_scene(actual[:3], actual[3])
        record['stage'] = 'arrival_observation'
        self.arm_segment('execution', f'station{number}:transport->arrival_scan', self.q(),
                         station['station_home'], execute=True)
        tick = time.monotonic()
        self.spin(.25)
        fresh, frame = self.observation()
        self.save_frame(self.out/f'station{number:02d}_arrival', frame)
        self.write(f'station{number:02d}_arrival_pnp.json', dict(stamp=frame['stamp_s'], observations=fresh))
        record.update(arrival_observed_remaining=sorted(remaining & fresh.keys()),
                      arrival_scan_wall_s=time.monotonic() - tick)
        previous = 'arrival_scan'
        for mid in station['target_order']:
            record.update(stage='target_confirmation', active_target=mid)
            tick = time.monotonic()
            scout = station['arm_views'][mid]
            if mid not in fresh:
                record['stage'] = 'arrival_probe'
                fresh, frame = self.probe_target(number, mid, previous, scout, actual)
                previous = f'probe_{mid}'
            measured = fresh[mid]
            drift, _ = errors(measured['marker_world'], self.known[mid]['marker_world'])
            if drift > .10 or not np.all(np.abs(self.base-actual) < [.006, .006, .012, .006]):
                raise RuntimeError(f'arrival_remeasurement_inconsistent:{mid}')
            self.save_frame(self.out/f'id{mid}_remeasure', frame, measured)
            measurement_stamp = frame['stamp_s']
            final, fresh, frame = self.capture_target(
                number, mid, previous, measured, measurement_stamp, actual, record)
            self.write(f'id{mid}_confirmed_view.json', dict(final, base_pose=actual,
                       measurement_stamp_s=measurement_stamp, marker_displacement_m=drift))
            self.save_frame(self.out/f'id{mid}_photo', frame, fresh[mid])
            self.report['photos'].append(mid)
            self.event('photo_saved', mid, station=number, stamp_s=frame['stamp_s'],
                       camera=final['camera_base'], q=final['q'])
            remaining.remove(mid)
            record['photos'].append(dict(id=mid, stamp_s=frame['stamp_s'], wall_s=time.monotonic()-tick))
            self.write('multistation_execution.json', self.report['stations'])
            previous = mid
        record['stage'] = 'retreat'
        self.arm_segment('execution', f'station{number}:{previous}->transport', self.q(), self.home, execute=True)
        record['stage'] = 'complete'

    def run_stations(self, start):
        self.report.update(initial_base_pose=start, planning_passed=False, stations=[],
                           failure_stage='task_planning')
        tick = time.monotonic()
        try:
            stations = self.plan_multistation(start)
        finally:
            self.report['task_planning_wall_s'] = time.monotonic() - tick
        self.report.update(planning_passed=True, planned_station_count=len(stations), failure_stage='execution')
        remaining = set(self.known)
        for station in stations:
            record = dict(index=station['index'], target_order=station['target_order'], stage='base_drive', photos=[])
            self.report['stations'].append(record)
            tick = time.monotonic()
            try:
                self.execute_station(station, record, remaining)
            finally:
                record['wall_s'] = time.monotonic() - tick
                self.report['remaining_ids'] = sorted(remaining)
                self.write('multistation_execution.json', self.report['stations'])
        distinct = []
        for record in self.report['stations']:
            xy = record['actual_pose'][:2]
            if all(np.linalg.norm(xy - old) > .02 for old in distinct):
                distinct.append(xy)
        self.report['actual_distinct_station_count'] = len(distinct)
        if len(distinct) < 2:
            self.report['failure_stage'] = 'multistation_acceptance'
            raise RuntimeError('fewer_than_two_distinct_actual_stations')
        self.report['failure_stage'] = None
