"""多站巡检仿真应用：视觉观测生成候选，MoveIt 和仿真地图验证方案。"""
import time

import numpy as np

from mobile_geometry import path_cost
from inspection_core.mobile_planning import MobileStationPlanner
from inspection_core.capture_geometry import compare_camera_feedback
from run_mobile_inspection import MobileInspection, TARGET_KEEPOUT_MIN
from run_inspection import errors, robot_state, LIMITS
from moveit_msgs.srv import GetStateValidity
from visual_recovery_geometry import (ARRIVAL_BUDGET_S, MIN_CENTER_SHIFT_M,
                                      alternate_centers, visibility)
from gazebo_station_backend import (GazeboStationBackend, SIM_ARRIVAL_TOLERANCES,
                                    SIM_FEEDBACK_FRESHNESS_S)
from inspection_core.execution import StationObservation, execute_station_sequence, execute_station_targets
from inspection_core.station_work import StationMove, transfer


class MultiStationInspection(MobileInspection):
    """在旧仿真应用上执行候选站位搜索、路径复核和逐段反馈记录。"""

    def audit(self, qs):
        """在同一规划场景内分批查询轨迹，所有采样点均通过后才放行。"""
        qs = np.asarray(qs, dtype=float)
        if (qs.ndim != 2 or not len(qs) or qs.shape[1] != len(LIMITS)
                or not np.isfinite(qs).all() or np.any(np.abs(qs) > LIMITS)):
            return False
        # 保留原 0.04 rad 插值上限，只合并连续段共享的端点。
        points = [qs[0]]
        for start, end in zip(qs, qs[1:]):
            steps = int(np.ceil(np.max(np.abs(end - start)) / .04))
            if steps:
                points.extend(np.linspace(start, end, steps + 1)[1:])
        client = self.clients['valid']
        started = time.monotonic()
        next_report = started + 10.
        # 限制在途的只读请求数。超时、异常或任一点碰撞均不允许执行。
        for offset in range(0, len(points), 8):
            pending = []
            try:
                for q in points[offset:offset + 8]:
                    request = GetStateValidity.Request(robot_state=robot_state(q), group_name='rm_group')
                    pending.append(client.call_async(request))
                    self.stats['collision_checks'] += 1
                self.until(lambda: all(future.done() for future in pending), 10.)
                if not all(future.result().valid for future in pending):
                    return False
            finally:
                for future in pending:
                    if not future.done():
                        future.cancel()
            now = time.monotonic()
            if now >= next_report:
                self.event('arm_audit_progress', station=getattr(self, 'station', None),
                           checked=offset + len(pending), total=len(points), wall_s=now-started)
                next_report = now + 10.
        return True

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
        """用核心管理多站决策，仿真 adapter 按原序逐个查询候选环境。"""
        observed = self.known
        views = {}
        for mid, obs in observed.items():
            views[mid] = list(self.view_tiers(obs))
            self.event('planning_views_ready', mid, count=len(views[mid]))
        planner = MobileStationPlanner(
            observed, start,
            neighbor_distance_m=float(
                self.optimization.get("nomination_neighbor_distance_m", 0.85)),
            station_budget=self.args.station_budget)
        stations = planner.stations
        self.write('multistation_plan.json', dict(start=start, stations=stations))
        while True:
            request = planner.next_request()
            if request is None:
                break
            if request['kind'] == 'rank_sites':
                group = request['group']
                self.station = len(stations) + 1
                self.world.height = float(start[3])
                self.known = {mid: observed[mid] for mid in group}
                try:
                    ranked = self.sites(start, {mid: views[mid] for mid in group})
                finally:
                    self.known = observed
                self.event('planning_sites_ranked', station=self.station, ids=sorted(group), count=len(ranked))
                planner.provide_ranked_sites(ranked)
                continue

            candidate = request['candidate']
            selected = self._evaluate_multistation_candidate(
                request['start'], candidate, request['distances'],
                request['target_order'], views)
            chosen = planner.provide_candidate_evaluation(selected)
            if chosen is not None:
                start = chosen['base_path'][-1]
                self.write('multistation_plan.json', dict(
                    start=self.report['initial_base_pose'], stations=stations,
                    unassigned_ids=sorted(planner.pending)))
        if self.optimization.get('station_visit_order') == 'greedy_trajectory_time':
            from compare_station_orders import order_live_plan
            stations = order_live_plan(self, stations)
            self.write('multistation_plan.json', dict(start=self.report['initial_base_pose'], stations=stations,
                                                     unassigned_ids=[], order_policy='greedy_trajectory_time'))
        return stations

    def _evaluate_multistation_candidate(self, start, candidate, distances, order, views):
        """按旧顺序执行一个候选的仿真查询，完整成功后返回核心评估数据。"""
        site, height = candidate['pose'], float(candidate['height_hint_m'])
        if min(distances.values()) < TARGET_KEEPOUT_MIN:
            return None
        path = self.base_leg(start, site, height)
        if path is None:
            return None
        self.sync_scene(site, height)
        if not self.valid(self.home):
            self.reject('multistation_plan', 'transport_home_in_collision', site=site, height=height)
            return None

        current = self.home.copy()
        arm_views, segments = {}, []
        previous = 'transport'
        for mid in order:
            label = f'station{self.station}:{previous}->{mid}'
            self.event('planning_target_begin', mid, station=self.station, label=label)
            tick = time.monotonic()
            view, trajectory = self.choose_view(
                mid, views[mid], site, current, stage='multistation_plan',
                current_height=height, fixed_height=True, station_source=candidate['source'])
            segment = self.path_evidence('planning', label, current, trajectory, tick)
            if segment is None:
                continue
            arm_views[mid] = view
            segments.append(segment)
            current = view['q']
            previous = mid
        if not arm_views:
            return None
        retreat = self.arm_segment(
            'planning', f'station{self.station}:{previous}->transport', current, self.home)
        if retreat is None:
            return None
        return dict(base_path=path, arm_views=arm_views,
                    arm_segments=segments + [retreat], transport_q=self.home.copy())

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
        if (time.monotonic() - self.base_received_wall >= SIM_FEEDBACK_FRESHNESS_S
                or not np.all(np.abs(self.base - actual) < SIM_ARRIVAL_TOLERANCES)):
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
                if not np.all(np.abs(self.base-actual) < SIM_ARRIVAL_TOLERANCES):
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
                          clock=time.monotonic, timeout=180.,
                          freshness_s=SIM_FEEDBACK_FRESHNESS_S,
                          tolerances=SIM_ARRIVAL_TOLERANCES)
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

        def probe(mid, previous, scout):
            found, sample = self.probe_target(number, mid, previous, scout, actual)
            return StationObservation(found, sample['stamp_s'], sample)

        def save_measurement(mid, observation):
            measured = observation.targets[mid]
            drift, _ = errors(measured['marker_world'], self.known[mid]['marker_world'])
            if drift > .10 or not np.all(np.abs(self.base-actual) < SIM_ARRIVAL_TOLERANCES):
                raise RuntimeError(f'arrival_remeasurement_inconsistent:{mid}')
            self.save_frame(self.out/f'id{mid}_remeasure', observation.frame, measured)
            return drift

        def capture(mid, previous, observation, drift):
            final, found, sample = self.capture_target(
                number, mid, previous, observation.targets[mid], observation.stamp_s, actual, record)
            self.write(f'id{mid}_confirmed_view.json', dict(final, base_pose=actual,
                       measurement_stamp_s=observation.stamp_s, marker_displacement_m=drift))
            self.save_frame(self.out/f'id{mid}_photo', sample, found[mid])
            return StationObservation(found, sample['stamp_s'], sample), final

        def photo_saved(mid, stamp_s, final):
            self.event('photo_saved', mid, station=number, stamp_s=stamp_s,
                       camera=final['camera_base'], q=final['q'])

        def retreat(previous):
            self.arm_segment('execution', f'station{number}:{previous}->transport',
                             self.q(), self.home, execute=True)

        execute_station_targets(
            station['target_order'], station['arm_views'], StationObservation(fresh, frame['stamp_s'], frame),
            record, remaining, self.report['photos'], probe=probe, save_measurement=save_measurement,
            capture=capture, photo_saved=photo_saved,
            write_execution=lambda: self.write('multistation_execution.json', self.report['stations']),
            retreat=retreat, clock=time.monotonic)

    def run_stations(self, start):
        # 任务级顺序和报告归核心管理，规划、站点动作、存盘和时间仍由仿真注入。
        execute_station_sequence(
            start, self.known, self.report,
            plan_stations=self.plan_multistation,
            execute_station=self.execute_station,
            write_execution=lambda stations: self.write('multistation_execution.json', stations),
            clock=time.monotonic,
            minimum_station_count=2,
            minimum_station_separation_m=.02)
