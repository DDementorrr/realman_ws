"""环境无关的多站规划、逐站执行和结果汇总流程。"""

from collections.abc import Mapping
from dataclasses import dataclass

import numpy as np

from .station_work import is_finite_four_vector


@dataclass(frozen=True)
class StationObservation:
    """单帧目标观测和采集时间。原始帧由环境适配器解释。"""

    targets: Mapping
    stamp_s: float
    frame: object


def execute_station_targets(target_order, probe_hints, observation, record, remaining_ids,
                            completed_ids, *, probe, save_measurement, capture, photo_saved,
                            write_execution, retreat, clock):
    """按站内顺序复测并拍照，保留最近一次有效观测供下一目标复用。

    复测保存返回供拍摄使用的环境数据。拍摄回调保存照片后返回新观测和照片事件数据，
    并在执行中更新确认和拍照阶段。检查、重试和原始数据持久化由回调完成。
    """
    previous = 'arrival_scan'
    for target_id in target_order:
        record.update(stage='target_confirmation', active_target=target_id)
        started = clock()
        hint = probe_hints[target_id]
        if target_id not in observation.targets:
            record['stage'] = 'arrival_probe'
            observation = probe(target_id, previous, hint)
            previous = f'probe_{target_id}'
        measurement = save_measurement(target_id, observation)
        observation, photo = capture(target_id, previous, observation, measurement)
        completed_ids.append(target_id)
        photo_saved(target_id, observation.stamp_s, photo)
        remaining_ids.remove(target_id)
        record['photos'].append(dict(id=target_id, stamp_s=observation.stamp_s,
                                     wall_s=clock() - started))
        write_execution()
        previous = target_id
    record['stage'] = 'retreat'
    retreat(previous)
    record['stage'] = 'complete'


def execute_station_sequence(start, target_ids, report, *, plan_stations, execute_station,
                             write_execution, clock, minimum_station_count,
                             minimum_station_separation_m):
    """调用环境规划器和站点执行器，维护多站流程及共用报告状态。

    规划、单站动作、记录持久化和时间源都由调用方提供。每个站点执行器应把
    四维实测 ``actual_pose`` 写入记录，只从 ``remaining_ids`` 移除本站目标，
    并在完成本站全部动作后将 ``stage`` 置为 ``complete``。
    """
    remaining_ids = set(target_ids)
    report.update(initial_base_pose=start, planning_passed=False, planned_station_count=0, stations=[],
                  failure_stage='task_planning', remaining_ids=sorted(remaining_ids))
    report.pop('actual_distinct_station_count', None)
    started = clock()
    try:
        stations = plan_stations(start)
    finally:
        report['task_planning_wall_s'] = clock() - started

    report['planned_station_count'] = len(stations)
    unassigned = remaining_ids.copy()
    for station in stations:
        for target_id in station['target_order']:
            if target_id not in remaining_ids:
                raise RuntimeError(f'unknown_planned_target:{target_id}')
            if target_id not in unassigned:
                raise RuntimeError(f'duplicate_planned_target:{target_id}')
            unassigned.remove(target_id)
    if unassigned:
        raise RuntimeError(f'missing_planned_targets:{sorted(unassigned)}')

    report.update(planning_passed=True, failure_stage='execution')
    positions = []
    for station in stations:
        record = dict(index=station['index'], target_order=station['target_order'],
                      stage='base_drive', photos=[])
        report['stations'].append(record)
        expected_remaining = remaining_ids.difference(station['target_order'])
        started = clock()
        try:
            execute_station(station, record, remaining_ids)
        finally:
            record['wall_s'] = clock() - started
            report['remaining_ids'] = sorted(remaining_ids)
            write_execution(report['stations'])
        if record.get('stage') != 'complete':
            raise RuntimeError(f"station_not_complete:{record['index']}:{record.get('stage')}")
        actual = record.get('actual_pose')
        if not is_finite_four_vector(actual):
            raise RuntimeError(f"invalid_actual_station_pose:{record['index']}")
        if remaining_ids != expected_remaining:
            raise RuntimeError(f"invalid_station_remaining_targets:{record['index']}")
        positions.append(np.asarray(actual[:2], dtype=float))

    distinct = []
    for xy in positions:
        if all(np.linalg.norm(xy - previous) > minimum_station_separation_m
               for previous in distinct):
            distinct.append(xy)
    report['actual_distinct_station_count'] = len(distinct)
    if len(distinct) < minimum_station_count:
        report['failure_stage'] = 'multistation_acceptance'
        raise RuntimeError(f'fewer_than_{minimum_station_count}_distinct_actual_stations')
    report['failure_stage'] = None
