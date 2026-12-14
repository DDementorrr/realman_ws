#!/usr/bin/env python3
"""从已归档计划/反馈做离线预演。没有 ROS、驱动、设备或 EXECUTE。"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src/inspection_pkg'))
from inspection_pkg.inspection_safety import MARGIN, NAMES, turning_points
from inspection_pkg.station_work import StationFeedback, StationMove, StationResult, UnsupportedA2W, transfer
from mobile_geometry import base_tf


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


def checked_transfer(request, samples, *, ready=True, cancel=lambda: False):
    clock = [10.]
    mock = MockBase(clock, samples, cancel)
    result = transfer(request, mock, transport_ready=ready, clock=lambda:clock[0], timeout=2.)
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
    return results


def simulate_arm(start, path, received_s, controller_status):
    if received_s < 10.5:
        return 'feedback_lost'
    if not controller_status:
        return 'controller_rejected'
    if np.max(np.abs(np.asarray(start)-path[0])) > .015:
        return 'start_state_changed'
    return 'mock_ack_and_arrival'


def run(folder):
    events = [json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    execution = json.loads((folder/'multistation_execution.json').read_text())
    assert len(execution) >= 2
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
        motion = turning_points(e['start_q'],path)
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
                runtime='offline only, no physical interface or ROS initialized')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    args=parser.parse_args()
    print(json.dumps(run(args.run),indent=2))


if __name__=='__main__':
    main()
