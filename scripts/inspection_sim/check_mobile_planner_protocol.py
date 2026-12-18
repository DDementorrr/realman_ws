#!/usr/bin/env python3
"""离线核对多站 planner 协议及迁移前搜索控制流语义。"""

from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'src' / 'inspection_core'))

from inspection_core.mobile_candidates import (
    nomination_groups_nearest_start,
    station_target_order,
)
from inspection_core.mobile_planning import MobileStationPlanner


def observations(positions):
    """构造只供纯数据 planner 使用的合成目标观测。"""
    result = {}
    for target_id, (x, y) in positions.items():
        marker = np.eye(4)
        marker[:2, 3] = [x, y]
        result[target_id] = {'marker_world': marker}
    return result


def candidate(key, x, y=1.0):
    """构造不含环境对象的合成站位候选。"""
    return dict(key=key, pose=np.array([x, y, 0.0]), source='offline',
                height_hint_m=0.0)


def assessment(target_ids, endpoint_x):
    """构造 adapter 合法评估的最小字段集合。"""
    return dict(
        arm_views={target_id: {'q': np.full(6, target_id)} for target_id in target_ids},
        base_path=np.array([[0.0, 0.0, 0.0, 0.0],
                            [endpoint_x, 1.0, 0.0, 0.0]]),
        arm_segments=[{'accepted': True}],
        transport_q=np.zeros(6),
    )


def legacy_plan(observed, ranked_by_group, assessments, station_budget, start):
    """复现迁移前的组循环、严格覆盖比较和组覆盖早停表达式。"""
    pending = set(observed)
    stations = []
    trace = []
    start = np.asarray(start).copy()

    while pending:
        groups = nomination_groups_nearest_start(
            observed, pending, start[:2], neighbor_distance_m=0.85)
        selected = None
        for group in groups:
            group_key = tuple(group)
            trace.append(('rank_sites', group_key))
            best = None
            for item in ranked_by_group.get(group_key, [])[:station_budget]:
                _, target_order = station_target_order(
                    observed, pending, group, item['pose'][:2])
                trace.append(('evaluate_candidate', group_key, item['key']))
                result = assessments.get((group_key, item['key']))
                if result is None:
                    continue

                target_ids = list(result['arm_views'])
                replace_best = (best is None or
                                len(target_ids) > len(best['target_order']))
                stop_group = set(group).issubset(target_ids)
                if replace_best:
                    best = dict(
                        item,
                        index=len(stations) + 1,
                        base_path=result['base_path'],
                        target_order=target_ids,
                        arm_views=result['arm_views'],
                        arm_segments=result['arm_segments'],
                        transport_q=result['transport_q'],
                    )
                if stop_group:
                    break

            if best is not None:
                selected = best
                break

        if selected is None:
            raise RuntimeError(
                f'no_station_with_continuous_path_for_remaining:{sorted(pending)}')
        stations.append(selected)
        pending.difference_update(selected['target_order'])
        start = selected['base_path'][-1]

    return stations, trace, pending, start


def planner_plan(observed, ranked_by_group, assessments, station_budget, start):
    """按核心请求逐次提供 adapter 结果，并记录请求和站位状态。"""
    planner = MobileStationPlanner(
        observed, start, neighbor_distance_m=0.85, station_budget=station_budget)
    trace = []
    while True:
        request = planner.next_request()
        if request is None:
            return planner.stations, trace, planner.pending, planner.start
        if request['kind'] == 'rank_sites':
            group_key = tuple(request['group'])
            trace.append(('rank_sites', group_key))
            planner.provide_ranked_sites(ranked_by_group.get(group_key, []))
            continue

        group_key = tuple(request['group'])
        key = (group_key, request['candidate']['key'])
        trace.append(('evaluate_candidate', group_key, key[1]))
        result = assessments.get(key)
        if isinstance(result, Exception):
            raise result
        planner.provide_candidate_evaluation(result)


class DuplicateTargetMapping(dict):
    """模拟违反唯一键约定的 Mapping，验证重复编号防线。"""

    def __iter__(self):
        return iter((1, 1))

    def __len__(self):
        return 2


def requested_planner(observed, candidates):
    """请求一组候选评估，供协议边界负例复用。"""
    planner = MobileStationPlanner(
        observed, [0.0, 0.0, 0.0, 0.0],
        neighbor_distance_m=0.85, station_budget=4)
    rank_request = planner.next_request()
    planner.provide_ranked_sites(candidates)
    evaluation_request = planner.next_request()
    return planner, evaluation_request


def check_invalid_evaluations():
    """确认无效评估报错且不推进候选状态。"""
    observed = observations({1: (0.0, 0.0), 2: (5.0, 0.0)})
    item = candidate('only_first', 0.0)
    planner, request = requested_planner(observed, [item])

    invalid_results = [
        (dict(arm_views={}, base_path=np.ones((2, 4)),
              arm_segments=[{}], transport_q=np.zeros(6)), 'at least one target'),
        (dict(arm_views={2: {'q': np.ones(6)}}, base_path=np.ones((2, 4)),
              arm_segments=[{}], transport_q=np.zeros(6)), 'unrequested target IDs'),
        (dict(arm_views=DuplicateTargetMapping({1: {'q': np.ones(6)}}),
              base_path=np.ones((2, 4)), arm_segments=[{}], transport_q=np.zeros(6)),
         'duplicate target IDs'),
        (dict(arm_views={1: {'q': np.ones(6)}}, base_path=np.empty((0, 4)),
              arm_segments=[{}], transport_q=np.zeros(6)), 'base_path'),
    ]
    for result, expected in invalid_results:
        try:
            planner.provide_candidate_evaluation(result)
        except ValueError as exc:
            assert expected in str(exc), (expected, str(exc))
        else:
            raise AssertionError(f'invalid evaluation was accepted: {expected}')
        assert planner.candidate_index == 0
        assert planner.next_request()['target_order'] == request['target_order']

    planner.pending.remove(1)
    try:
        planner.provide_candidate_evaluation(None)
    except RuntimeError as exc:
        assert 'pending target set changed' in str(exc)
    else:
        raise AssertionError('changed pending set was accepted')

    duplicate_response_planner, _ = requested_planner(observed, [item])
    duplicate_response_planner.provide_candidate_evaluation(
        assessment([1], 1.0))
    try:
        duplicate_response_planner.provide_candidate_evaluation(None)
    except RuntimeError as exc:
        assert 'without an evaluate_candidate request' in str(exc)
    else:
        raise AssertionError('duplicate response was accepted')


def main():
    """运行旧控制流差分及协议边界检查。"""
    # 覆盖增加替换旧 best，同覆盖候选覆盖提名组时停止并保留旧 best。
    observed = observations({1: (0.0, 0.0), 2: (0.7, 0.0), 3: (1.8, 0.0)})
    group = tuple(nomination_groups_nearest_start(
        observed, set(observed), [0.0, 0.0], neighbor_distance_m=0.85)[0])
    assert group == (1, 2)
    candidates = [candidate('first', 0.35, 0.0), candidate('better', 0.35, 0.0),
                  candidate('covers_group', 0.35, 0.0)]
    ranked = {group: candidates}
    evaluations = {
        (group, 'first'): assessment([1], 4.0),
        (group, 'better'): assessment([1, 3], 5.0),
        (group, 'covers_group'): assessment([1, 2], 6.0),
        ((2,), 'finish'): assessment([2], 7.0),
    }
    ranked[(2,)] = [candidate('finish', 0.7)]
    old = legacy_plan(observed, ranked, evaluations, 3, [0.0, 0.0, 0.0, 0.0])
    new = planner_plan(observed, ranked, evaluations, 3, [0.0, 0.0, 0.0, 0.0])
    assert old[1] == new[1]
    assert old[0][0]['key'] == new[0][0]['key'] == 'better'
    assert old[2] == new[2] == set()
    assert old[3].tolist() == new[3].tolist() == [7.0, 1.0, 0.0, 0.0]
    assert [row[2] for row in new[1] if row[0] == 'evaluate_candidate'] == [
        'first', 'better', 'covers_group', 'finish']

    # 跳过无可行候选的先行提名组，选择下一个可行组中的 best。
    two_targets = observations({1: (0.0, 0.0), 2: (2.0, 0.0)})
    first_group, second_group = nomination_groups_nearest_start(
        two_targets, set(two_targets), [0.0, 0.0], neighbor_distance_m=0.85)
    ranked_groups = {
        tuple(first_group): [candidate('unavailable', 0.0)],
        tuple(second_group): [candidate('cover_both', 1.0, 0.0)],
    }
    group_assessments = {
        (tuple(first_group), 'unavailable'): None,
        (tuple(second_group), 'cover_both'): assessment([1, 2], 8.0),
    }
    old_groups = legacy_plan(two_targets, ranked_groups, group_assessments, 2,
                             [0.0, 0.0, 0.0, 0.0])
    new_groups = planner_plan(two_targets, ranked_groups, group_assessments, 2,
                              [0.0, 0.0, 0.0, 0.0])
    assert old_groups[1] == new_groups[1]
    assert old_groups[1][0] == ('rank_sites', tuple(first_group))
    assert old_groups[0][0]['key'] == new_groups[0][0]['key'] == 'cover_both'

    # 预算截断与旧切片位置一致，第三个候选不会被请求。
    old_budget = legacy_plan(observed, ranked, evaluations, 2,
                             [0.0, 0.0, 0.0, 0.0])
    new_budget = planner_plan(observed, ranked, evaluations, 2,
                              [0.0, 0.0, 0.0, 0.0])
    assert old_budget[1] == new_budget[1]
    assert [row[2] for row in new_budget[1] if row[0] == 'evaluate_candidate'] == [
        'first', 'better', 'finish']

    # 多站状态按路径末点重排提名组，pending 和站位次序与旧循环一致。
    spread = observations({1: (0.0, 0.0), 2: (3.0, 0.0), 3: (6.0, 0.0)})
    ranked_spread = {(1,): [candidate('one', 0.0)],
                     (2,): [candidate('two', 3.0)],
                     (3,): [candidate('three', 6.0)]}
    evaluated_spread = {
        ((1,), 'one'): assessment([1], 10.0),
        ((2,), 'two'): assessment([2], 20.0),
        ((3,), 'three'): assessment([3], 30.0),
    }
    old_spread = legacy_plan(spread, ranked_spread, evaluated_spread, 2,
                             [0.0, 0.0, 0.0, 0.0])
    new_spread = planner_plan(spread, ranked_spread, evaluated_spread, 2,
                              [0.0, 0.0, 0.0, 0.0])
    assert old_spread[1] == new_spread[1]
    assert [row['key'] for row in old_spread[0]] == [
        row['key'] for row in new_spread[0]] == ['one', 'three', 'two']
    assert old_spread[2] == new_spread[2] == set()
    assert old_spread[3].tolist() == new_spread[3].tolist() == [20.0, 1.0, 0.0, 0.0]

    # 空候选、失败评估和查询异常继续采用原无站位错误/异常传播。
    try:
        planner_plan(spread, {}, {}, 2, [0.0, 0.0, 0.0, 0.0])
    except RuntimeError as exc:
        assert str(exc) == 'no_station_with_continuous_path_for_remaining:[1, 2, 3]'
    else:
        raise AssertionError('empty candidate groups did not fail')
    try:
        planner_plan(spread, {(1,): [candidate('failed', 0.0)]},
                     {((1,), 'failed'): None}, 2, [0.0, 0.0, 0.0, 0.0])
    except RuntimeError as exc:
        assert str(exc) == 'no_station_with_continuous_path_for_remaining:[1, 2, 3]'
    else:
        raise AssertionError('failed candidate did not preserve no-station error')
    try:
        planner_plan(spread, {(1,): [candidate('query_error', 0.0)]},
                     {((1,), 'query_error'): ValueError('adapter query failed')},
                     2, [0.0, 0.0, 0.0, 0.0])
    except ValueError as exc:
        assert str(exc) == 'adapter query failed'
    else:
        raise AssertionError('adapter exception was swallowed')

    check_invalid_evaluations()
    print('PASS: mobile planner protocol and legacy control-flow differential')


if __name__ == '__main__':
    main()
