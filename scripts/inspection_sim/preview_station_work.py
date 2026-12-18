#!/usr/bin/env python3
"""从已归档计划/反馈做离线预演。没有 ROS、驱动、设备或 EXECUTE。"""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/inspection_core'))
sys.path.insert(0, str(ROOT/'src/inspection_pkg'))
from inspection_pkg.inspection_safety import MARGIN, NAMES
from inspection_core.execution import StationObservation, execute_station_sequence, execute_station_targets
from inspection_core.joint_paths import turning_points
from inspection_core.station_work import StationFeedback, StationMove, StationResult, transfer
from inspection_pkg.station_work import UnsupportedA2W
from mobile_geometry import base_tf
from simulation_profile import SIM_ARRIVAL_TOLERANCES, SIM_FEEDBACK_FRESHNESS_S


class MockBase:
    def __init__(self, clock, samples, cancel_during=lambda: False):
        self.clock = clock
        self.samples = samples
        self.cancel_during = cancel_during
        self.stopped = False
        self.path = None

    def travel(self, request, deadline, cancelled):
        self.path = request.path
        for now, feedback in self.samples:
            self.clock[0] = now
            if cancelled() or self.cancel_during():
                return StationResult('cancelled')
            if now > deadline:
                return StationResult('timeout')
            if feedback is not None and feedback.settled:
                return StationResult('arrived', feedback)
        return StationResult('not_at_station')

    def stop(self):
        self.stopped = True
        return StationResult('stopped')


def checked_transfer(request, samples, *, ready=True, cancel=lambda: False,
                     tolerances=SIM_ARRIVAL_TOLERANCES):
    clock = [10.]
    mock = MockBase(clock, samples, cancel)
    result = transfer(request, mock, transport_ready=ready, clock=lambda:clock[0], timeout=2.,
                      freshness_s=SIM_FEEDBACK_FRESHNESS_S, tolerances=tolerances)
    return result, mock


def check_faults():
    op = StationMove(2, ((0.,0.,0.,.3),(1.,-.5,.3,.4)))
    good = StationFeedback(op.path[-1],11.,True,'mock')
    tests = {
        'world_xy_yaw_and_height': ([(11.,good)],True,lambda:False,'arrived'),
        'cancellation': ([(11.,good)],True,lambda:True,'cancelled'),
        'stale_feedback': ([(11.,StationFeedback(good.pose,10.,True,'mock'))],True,lambda:False,'stale_feedback'),
        'incorrect_direction': ([(11.,StationFeedback((-1.,.5,-.3,.4),11.,True,'mock'))],True,lambda:False,'not_at_station'),
        'not_stopped': ([(11.,StationFeedback(good.pose,11.,False,'mock'))],True,lambda:False,'not_at_station'),
        'timeout': ([(13.,None)],True,lambda:False,'timeout'),
        'arm_not_stowed': ([(11.,good)],False,lambda:False,'arm_not_stowed')}
    results = {}
    for name,(samples,ready,cancel,want) in tests.items():
        result, mock = checked_transfer(op,samples,ready=ready,cancel=cancel)
        assert result.state == want, (name,result)
        assert mock.stopped == (want not in ('arrived','arm_not_stowed'))
        if want == 'arrived':
            assert mock.path[-1] == (1.,-.5,.3,.4)
        results[name] = dict(result=result.state, stop_called=mock.stopped,
                             remeasure_allowed=result.state=='arrived')
    unsupported = UnsupportedA2W().travel(op,12.,lambda:False)
    assert unsupported.state == 'unsupported'
    results['a2w'] = dict(result=unsupported.state, remeasure_allowed=False)
    for tolerances in ((), (0., 0., 0.), (0.,) * 5, (0., 0., 0., math.nan),
                       (0., 0., 0., math.inf), (0., 0., 0., -.01)):
        result, mock = checked_transfer(op, [(11., good)], tolerances=tolerances)
        assert result.state == 'invalid_request' and mock.path is None and not mock.stopped
    for pose in (good.pose[:3], good.pose + (0.,), good.pose[:3] + (math.nan,),
                 good.pose[:3] + (math.inf,)):
        result, mock = checked_transfer(op, [(11., StationFeedback(pose, 11., True, 'mock'))])
        assert result.state == 'not_at_station' and mock.stopped
    results['invalid_tolerances'] = dict(rejected_before_travel=True, cases=6)
    results['invalid_feedback_pose'] = dict(stop_called=True, cases=4)

    limits = dict(transport_ready=True, timeout=2., freshness_s=.5,
                  tolerances=SIM_ARRIVAL_TOLERANCES)
    bad_inputs = [(op, {'timeout': None}), (op, {'timeout': -1}),
                  (op, {'freshness_s': '1'}), (op, {'freshness_s': math.inf}),
                  (StationMove(2, None), {}), (StationMove(2, ([],)), {}),
                  (StationMove(2, op.path, 'base_link'), {})]
    for request, changed in bad_inputs:
        mock = MockBase([10.], [])
        result = transfer(request, mock, clock=lambda: 10., **dict(limits, **changed))
        assert result.state == 'invalid_request' and mock.path is None and not mock.stopped
    for bad_clock in (None, math.nan, math.inf):
        mock = MockBase([10.], [])
        result = transfer(op, mock, clock=lambda: bad_clock, **limits)
        assert result.state == 'invalid_request' and mock.path is None and not mock.stopped

    # 两次读时钟分别用于动作截止时刻和整次到站反馈复核，覆盖恰好截止的样本。
    for feedback_stamp, final_time, expected in ((12., 12., 'arrived'),
            (12.1, 12., 'stale_feedback'), (11.49, 12., 'stale_feedback'),
            (None, 12., 'stale_feedback'), (12., 12.01, 'timeout'),
            (10., 9.99, 'timeout'), (12., math.nan, 'timeout')):
        feedback = StationFeedback(good.pose, feedback_stamp, True, 'mock')
        mock = MockBase([10.], [(11., feedback)])
        result = transfer(op, mock, clock=iter((10., final_time)).__next__, **limits)
        assert result.state == expected and mock.stopped == (expected != 'arrived')
    results['invalid_request_and_start_clock'] = dict(rejected_before_travel=True, cases=10)
    results['arrival_deadline_and_feedback_age'] = dict(cases=7)
    return results


def check_station_sequence():
    execution = [dict(index=1, target_order=[10], actual_pose=[1., 0., 0., .3],
                      stage='complete', photos=[dict(id=10)]),
                 dict(index=2, target_order=[45], actual_pose=[2., 0., 0., .3],
                      stage='complete', photos=[dict(id=45)])]

    def check(records, *, failure=None, stage=None, saved=0, skip_removal=False):
        report = {}
        snapshots = []
        clock = iter(range(2 * len(records) + 2)).__next__

        def execute(station, record, remaining):
            record.update(station)
            if not skip_removal:
                remaining.difference_update(photo['id'] for photo in station['photos'])

        try:
            execute_station_sequence(
                [0., 0., 0., .3], [10, 45], report, plan_stations=lambda _: records,
                execute_station=execute, write_execution=lambda rows: snapshots.append(deepcopy(rows)),
                clock=clock, minimum_station_count=2, minimum_station_separation_m=.02)
        except RuntimeError as exc:
            assert str(exc).startswith(failure or 'unexpected failure'), str(exc)
        else:
            assert failure is None, failure
            assert report['remaining_ids'] == []
            assert report['actual_distinct_station_count'] == len(records)
        assert report['failure_stage'] == stage
        assert report['planning_passed'] == (stage != 'task_planning')
        assert len(snapshots) == saved
        assert report['task_planning_wall_s'] == 1
        assert all(snapshot[-1]['wall_s'] == 1 for snapshot in snapshots)

    check(execution, saved=len(execution))
    first, *subsequent = execution
    order = first['target_order']
    for bad_order, reason in ((order[1:], 'missing_planned_targets'),
                              (order + order[:1], 'duplicate_planned_target'),
                              (order + [99], 'unknown_planned_target')):
        check([dict(first, target_order=bad_order), *subsequent], failure=reason, stage='task_planning')
    check([dict(first, stage='retreat'), *subsequent], failure='station_not_complete',
          stage='execution', saved=1)
    for pose in (None, [0., 0.], [0., 0., 0., math.nan]):
        check([dict(first, actual_pose=pose), *subsequent], failure='invalid_actual_station_pose',
              stage='execution', saved=1)
    check(execution, failure='invalid_station_remaining_targets', stage='execution', saved=1,
          skip_removal=True)
    return dict(completed_mock_stations=len(execution), rejected_faults=8)


def simulate_arm(start, path, received_s, controller_status):
    if received_s < 10.5:
        return 'feedback_lost'
    if not controller_status:
        return 'controller_rejected'
    if np.max(np.abs(np.asarray(start)-path[0])) > .015:
        return 'start_state_changed'
    return 'mock_ack_and_arrival'


def replay_station_targets(folder, events, execution):
    """用成功归档的帧与动作事件验证所有站内顺序。"""
    def load(stem):
        return json.loads((folder/f'{stem}.json').read_text())

    # 旧版记录仍可抽查站间交接和机械臂路径，不能用成功照片倒推缺失的观测。
    plan = load('multistation_plan')
    stations = plan['stations']
    if len(stations) != len(execution) or any(row['stage'] != 'complete' for row in execution):
        return dict(verified=False, reason='incomplete_execution')
    for proposed, recorded in zip(stations, execution):
        if (proposed['index'] != recorded['index']
                or proposed['target_order'] != recorded['target_order']):
            raise ValueError(f"第 {recorded['index']} 站的目标顺序与计划不符")
    if not any(e['phase'] == 'station_capture_window' for e in events):
        return dict(verified=False, reason='missing_station_capture_window')
    planned_ids = [mid for station in stations for mid in station['target_order']]
    if 'vision_stages' not in load(f'id{planned_ids[0]}_photo'):
        return dict(verified=False, reason='missing_vision_stages')

    def from_frame(sample):
        visible = {int(mid): None for mid, stages in sample['vision_stages'].items()
                   if stages['pnp'] == stages['depth'] == 'passed'}
        return StationObservation(visible, sample['stamp_s'], sample)

    probes = {(e['station'], e['id']): e for e in events if e['phase'] == 'arrival_probe_started'}
    captures = {}
    saved = {}
    retreats = set()
    for event in events:
        if event['phase'] == 'station_capture_window':
            captures.setdefault((event['station'], event['id']), []).append(event)
        elif event['phase'] == 'photo_saved':
            saved[event['station'], event['id']] = event['stamp_s']
        elif event['phase'] == 'multistation_arm_execution' and event['label'].endswith('->transport'):
            retreats.add(event['label'])
    photos, report, writes, replayed_probes = [], {}, [], []
    failed_capture_attempts = 0

    def execute(station, record, remaining):
        nonlocal failed_capture_attempts
        n = station['index']
        scan = load(f'station{n:02d}_arrival_pnp')
        arrival = StationObservation({int(mid): value for mid, value in scan['observations'].items()},
                                     scan['stamp'], scan)
        assert sorted(remaining & arrival.targets.keys()) == station['arrival_observed_remaining']
        record['actual_pose'] = station['actual_pose']

        def probe(mid, previous, hint):
            assert record['stage'] == 'arrival_probe' and hint == mid
            assert probes[n, mid]['previous'] == previous
            replayed_probes.append((n, mid))
            return from_frame(load(f'id{mid}_remeasure'))

        def save_measurement(mid, observation):
            measured = load(f'id{mid}_remeasure')
            assert measured['observation']['id'] == mid and observation.stamp_s == measured['stamp_s']
            return measured['stamp_s']

        def capture(mid, previous, observation, measurement_stamp):
            nonlocal failed_capture_attempts
            windows = captures[n, mid]
            assert [e['attempt'] for e in windows] == list(range(1, len(windows) + 1))
            assert [e['passed'] for e in windows] == [False] * (len(windows) - 1) + [True]
            failed_capture_attempts += len(windows) - 1
            record.update(stage='capture', view_attempt=len(windows))
            view = load(f'id{mid}_confirmed_view')
            photo = load(f'id{mid}_photo')
            assert photo['observation']['id'] == mid
            assert photo['stamp_s'] > measurement_stamp == view['measurement_stamp_s']
            label = f'station{n}:{previous if len(windows) == 1 else f"view_{mid}"}[{len(windows)}]->confirmed_{mid}'
            assert label in arm_executions
            return from_frame(photo), None

        def photo_saved(mid, stamp_s, _):
            assert photos[-1] == mid and mid in remaining and stamp_s == saved[n, mid]

        def write():
            assert photos[-1] not in remaining and photos[-1] == record['photos'][-1]['id']
            writes.append(('photo', n, photos[-1]))

        def retreat(previous):
            assert record['stage'] == 'retreat' and f'station{n}:{previous}->transport' in retreats

        execute_station_targets(
            station['target_order'], {mid: mid for mid in station['target_order']}, arrival,
            record, remaining, photos, probe=probe, save_measurement=save_measurement,
            capture=capture, photo_saved=photo_saved, write_execution=write, retreat=retreat,
            clock=lambda: 0.)
        assert record['stage'] == station['stage']
        assert [item['id'] for item in record['photos']] == [item['id'] for item in station['photos']]
        assert [item['stamp_s'] for item in record['photos']] == [item['stamp_s'] for item in station['photos']]

    arm_executions = {event['label'] for event in events if event['phase'] == 'multistation_arm_execution'}
    execute_station_sequence(
        execution[0]['base_start'], planned_ids, report, plan_stations=lambda _: execution,
        execute_station=execute, write_execution=lambda rows: writes.append(
            (rows[-1]['stage'], rows[-1]['index'])), clock=lambda: 0.,
        minimum_station_count=2, minimum_station_separation_m=.02)
    assert report['remaining_ids'] == [] and photos == planned_ids
    assert set(replayed_probes) == probes.keys()
    assert writes == [entry for station in execution for entry in (
        *[('photo', station['index'], mid) for mid in station['target_order']],
        ('complete', station['index']))]
    return dict(verified=True, stations=len(execution), photo_ids=photos, probes=len(replayed_probes),
                failed_capture_attempts=failed_capture_attempts, execution_writes=len(writes))


def run(folder):
    events = [json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    execution = json.loads((folder/'multistation_execution.json').read_text())
    if len(execution) < 2:
        raise ValueError(f'预演至少需要两站执行记录，当前只有 {len(execution)} 站')
    limits = yaml.safe_load((ROOT/'src/realman_rm65/rm_description/config/rm65b_joint_limits.yaml').read_text())['joint_limits']
    lower = np.asarray([limits[n]['min_position'] for n in NAMES])+MARGIN
    upper = np.asarray([limits[n]['max_position'] for n in NAMES])-MARGIN
    directions = []
    requests = {e['station']:e for e in events if e['phase']=='station_departure_requested'}
    gazebo = {e['station']:e for e in events if e['phase']=='station_base_result'}
    for index, station in enumerate(execution[:2]):
        n = station['index']
        path = requests[n]['world_path'] if n in requests else station['driven_path']
        op = StationMove(n,tuple(tuple(point) for point in path))
        actual = tuple(station['actual_pose'])
        stowed = index == 0 or any(e['phase']=='multistation_arm_execution' and
                    e['label']==f"station{n-1}:{execution[index-1]['target_order'][-1]}->transport" for e in events)
        arrival = StationFeedback(actual,11.,True,'recorded_gazebo_feedback_mock_clock')
        result, mock = checked_transfer(op,[(10.5,StationFeedback(op.path[0],10.5,False,'mock')),
                                            (11.,arrival)],ready=stowed)
        assert result.state=='arrived'
        assert (folder/f'station{n:02d}_arrival_pnp.json').is_file()
        directions.append(dict(station=n, request=op.path, gazebo_state=gazebo.get(n,{}).get('state','recorded_pre_contract_arrival'),
                               mock_state=result.state, actual_pose=actual, remeasure_allowed=True,
                               transport_confirmed=stowed))

    # 选第一条满足实机五度余量的已审计站内拍摄路径，不把其它不合格段当作实机可执行。
    checks = []
    verified_stations = set()
    done = {e['label']:e for e in events if e['phase']=='multistation_arm_execution'}
    for e in events:
        if (e['phase']!='multistation_arm_path' or e['path_phase']!='execution' or
                not e['accepted'] or '->confirmed_' not in e['label'] or e['label'] not in done):
            continue
        mid = int(e['label'].rsplit('_',1)[1])
        station_id = int(e['label'].split(':',1)[0][7:])
        if station_id>2 or station_id in verified_stations:
            continue
        station = execution[station_id-1]
        arrived = next(v for v in events if v['phase']=='multistation_arrived' and v['station']==station_id)
        assert arrived['wall_time_s'] <= e['wall_time_s'] <= done[e['label']]['wall_time_s']
        if mid not in station['target_order']:
            raise RuntimeError('target outside recorded station')
        view = json.loads((folder/f'id{mid}_confirmed_view.json').read_text())
        photo = json.loads((folder/f'id{mid}_photo.json').read_text())
        measurement = json.loads((folder/f'id{mid}_remeasure.json').read_text())
        path = np.asarray(e['q_path'])
        if not np.allclose(path[-1],view['q'],atol=.002,rtol=0):
            # 曾审计但没有生成有效照片的备选不作为实机预演输入。
            continue
        if np.any(path<lower) or np.any(path>upper):
            checks.append(dict(target=mid, status='rejected_five_degree_margin'))
            continue
        assert measurement['observation']['id']==photo['observation']['id']==mid
        assert photo['stamp_s']>measurement['stamp_s']==view['measurement_stamp_s']
        base = view['base_pose']
        np.testing.assert_allclose(base_tf(base[:3],base[3]) @ view['camera_base'],view['camera_world'],atol=1e-8)
        motion = turning_points(e['start_q'],path,NAMES)
        assert simulate_arm(e['start_q'],path,11.,True)=='mock_ack_and_arrival'
        assert simulate_arm(e['start_q'],path,10.,True)=='feedback_lost'
        assert simulate_arm(e['start_q'],path,11.,False)=='controller_rejected'
        actual_q = np.asarray(done[e['label']]['actual_q'])
        assert float(np.max(abs(actual_q-path[-1])))<.02
        checks.append(dict(target=mid,status='preview_only',station=station_id, moveit_samples=len(path),
                           movej_parameters_offline=[dict(joint=q.tolist(),dof=6,speed=15,block=False,trajectory_connect=0)
                                                     for q in motion[1:]],
                           recorded_gazebo_joint_error_rad=float(np.max(abs(actual_q-path[-1]))),
                           mock_rejection_stops=True,mock_missing_feedback_stops=True,
                           note='not approved or sent; simulated sampled trajectories are not physical MoveJ feedback'))
        verified_stations.add(station_id)
        if len(verified_stations)==2:
            break
    if verified_stations != {1,2}:
        raise RuntimeError('both recorded stations must supply an offline-previewable path')
    return dict(software_mock_checks=check_faults(), station_transfers=directions, arm_preview=checks,
                station_sequence=check_station_sequence(),
                recorded_station_targets=replay_station_targets(folder, events, execution),
                runtime='offline only, no physical interface or ROS initialized')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    args=parser.parse_args()
    try:
        result = run(args.run)
    except (ValueError, FileNotFoundError) as exc:
        parser.error(str(exc))
    print(json.dumps(result, indent=2))


if __name__=='__main__':
    main()
