"""移动巡检纯决策状态、地图证据整理与候选排序。"""

from collections.abc import Mapping

import numpy as np

from inspection_core.costs import path_cost
from inspection_core.mobile_candidates import (
    nomination_groups_nearest_start,
    station_target_order,
)


class MobileStationPlanner:
    """按需驱动多站纯决策，并等待 adapter 返回逐项环境评估。"""

    def __init__(self, observed, start, *, neighbor_distance_m, station_budget):
        self.observed = observed
        self.pending = set(observed)
        self.start = np.asarray(start)
        self.neighbor_distance_m = float(neighbor_distance_m)
        self.station_budget = int(station_budget)
        self.stations = []
        self._reset_groups()

    def _reset_groups(self):
        """以当前待办和起点重建提名组，沿用核心既有稳定顺序。"""
        self.groups = nomination_groups_nearest_start(
            self.observed, self.pending, self.start[:2],
            neighbor_distance_m=self.neighbor_distance_m)
        self.group_index = 0
        self.group = None
        self.candidates = []
        self.candidate_index = 0
        self.best = None
        self.request_kind = 'rank_sites'
        self._rank_request_issued = False
        self._active_candidate_request = None

    def next_request(self):
        """请求 adapter 排序当前组，或按顺序评估一个站位。"""
        if self.group_index >= len(self.groups):
            if not self.pending:
                return None
            raise RuntimeError(
                f'no_station_with_continuous_path_for_remaining:{sorted(self.pending)}')
        if self.request_kind == 'rank_sites':
            self._rank_request_issued = True
            return dict(kind='rank_sites', group=list(self.groups[self.group_index]))
        candidate = self.candidates[self.candidate_index]
        group = self.group
        distances, order = station_target_order(
            self.observed, self.pending, group, candidate['pose'][:2])
        self._active_candidate_request = dict(
            target_order=tuple(order), pending_ids=frozenset(self.pending))
        return dict(kind='evaluate_candidate', group=list(group), candidate=candidate,
                    start=self.start, distances=distances, target_order=list(order))

    def provide_ranked_sites(self, ranked):
        """接收当前提名组的仿真排序结果，并在核心内应用预算截断。"""
        if not self._rank_request_issued:
            raise RuntimeError('provide_ranked_sites called without a rank_sites request')
        self._rank_request_issued = False
        self.group = list(self.groups[self.group_index])
        self.candidates = list(ranked[:self.station_budget])
        self.candidate_index = 0
        self.best = None
        if self.candidates:
            self.request_kind = 'evaluate_candidate'
        else:
            self._finish_group()

    def provide_candidate_evaluation(self, assessment):
        """消费一个环境评估；仅完整通过撤退检查的结果可参与选站。"""
        request = self._active_candidate_request
        if request is None:
            raise RuntimeError(
                'provide_candidate_evaluation called without an evaluate_candidate request')
        if frozenset(self.pending) != request['pending_ids']:
            raise RuntimeError(
                'pending target set changed while candidate evaluation was outstanding')
        candidate = self.candidates[self.candidate_index]
        stop_group = False
        if assessment is not None:
            target_ids = self._validated_target_ids(assessment, request)
            replace_best, stop_group = station_candidate_decision(
                None if self.best is None else self.best['target_order'],
                target_ids, self.group)
            if replace_best:
                self.best = dict(
                    candidate, index=len(self.stations) + 1,
                    base_path=assessment['base_path'],
                    base_cost=path_cost(assessment['base_path']),
                    target_order=target_ids,
                    arm_views=assessment['arm_views'],
                    arm_segments=assessment['arm_segments'],
                    transport_q=assessment['transport_q'])

        self._active_candidate_request = None
        self.candidate_index += 1
        if stop_group or self.candidate_index >= len(self.candidates):
            return self._finish_group()
        return None

    @staticmethod
    def _validated_target_ids(assessment, request):
        """校验 adapter 回报的是当前请求中仍待完成的非空目标集合。"""
        if not isinstance(assessment, Mapping):
            raise TypeError('candidate assessment must be a mapping or None')
        required_fields = {'arm_views', 'base_path', 'arm_segments', 'transport_q'}
        missing_fields = required_fields.difference(assessment)
        if missing_fields:
            raise ValueError(
                f'candidate assessment missing fields: {sorted(missing_fields)}')

        arm_views = assessment['arm_views']
        if not isinstance(arm_views, Mapping):
            raise TypeError('candidate assessment arm_views must be a mapping')
        target_ids = list(arm_views)
        if not target_ids:
            raise ValueError('candidate assessment must cover at least one target')
        try:
            target_set = set(target_ids)
        except TypeError as exc:
            raise ValueError('candidate assessment target IDs must be hashable') from exc
        if len(target_set) != len(target_ids):
            raise ValueError('candidate assessment contains duplicate target IDs')

        requested_ids = set(request['target_order'])
        unrequested_ids = target_set.difference(requested_ids)
        if unrequested_ids:
            raise ValueError(
                f'candidate assessment includes unrequested target IDs: '
                f'{sorted(unrequested_ids, key=repr)}')

        no_longer_pending = target_set.difference(request['pending_ids'])
        if no_longer_pending:
            raise ValueError(
                f'candidate assessment includes non-pending target IDs: '
                f'{sorted(no_longer_pending, key=repr)}')

        try:
            base_path = np.asarray(assessment['base_path'])
        except (TypeError, ValueError) as exc:
            raise ValueError('candidate assessment base_path must be a numeric path') from exc
        if (base_path.ndim != 2 or base_path.shape[0] == 0 or
                base_path.shape[1] < 3 or
                not np.issubdtype(base_path.dtype, np.number) or
                np.iscomplexobj(base_path) or not np.isfinite(base_path).all()):
            raise ValueError(
                'candidate assessment base_path must contain finite real x, y, and yaw waypoints')
        try:
            segment_count = len(assessment['arm_segments'])
        except TypeError as exc:
            raise ValueError('candidate assessment arm_segments must be a sized sequence') from exc
        if segment_count == 0:
            raise ValueError('candidate assessment arm_segments must not be empty')
        for target_id, view in arm_views.items():
            if not isinstance(view, Mapping) or 'q' not in view:
                raise ValueError(
                    f'candidate assessment view for target {target_id!r} must include q')

        return target_ids

    def _finish_group(self):
        """保留当前 best 并停止当前组，或按原顺序进入下一组。"""
        selected = self.best
        if selected is not None:
            self.stations.append(selected)
            self.pending.difference_update(selected['target_order'])
            self.start = selected['base_path'][-1]
            self._reset_groups()
            return selected
        self.group_index += 1
        self.request_kind = 'rank_sites'
        return None

from inspection_core.candidate_ranking import roll_group_samples


def station_candidate_decision(best_target_ids, candidate_target_ids, nomination_group):
    """比较当前站位覆盖并判断是否可结束当前提名组搜索。

    覆盖数量严格增加时才替换最佳站位，同数沿用先遇到者。早停条件只看
    当前候选是否覆盖整个提名组，因此可能返回“停止”但“不替换最佳站位”。
    本函数只处理目标编号集合，不构造计划记录，也不触发环境查询。
    """
    candidate_target_ids = set(candidate_target_ids)
    best_count = -1 if best_target_ids is None else len(best_target_ids)
    should_replace_best = len(candidate_target_ids) > best_count
    should_stop_group = set(nomination_group).issubset(candidate_target_ids)
    return should_replace_best, should_stop_group


def rank_roll_candidates(candidates, top_k):
    """按调用方给出的逐高度评分，为同层级视点稳定排序并分出延后项。

    每项包含 ``view`` 和依次对应各底盘高度的 ``height_scores``。一个视点只保留
    最优高度的分数与地图命中状态；分数相同时沿用先出现的高度，视点同分时保留
    原始输入顺序。此函数不生成评分、不读取地图，也不查询 IK。
    """
    ranked = []
    for candidate in candidates:
        best_score = None
        best_map_hit = False
        for score, map_hit in candidate['height_scores']:
            if best_score is None or score < best_score:
                best_score = score
                best_map_hit = map_hit
        ranked.append(dict(score=best_score, view=candidate['view'], map_hit=best_map_hit))
    ranked.sort(key=lambda item: item['score'])
    return ranked[:top_k], ranked[top_k:]


def station_map_query_requests(sites, view_sets, heights, camera_flange, *, base_transform):
    """惰性生成供 adapter 查询降维地图的候选批次。

    返回顺序严格沿用站位、高度和 ``view_sets`` 目标顺序。每个目标只采样一次，
    世界系法兰矩阵与底盘位姿无关，换站时只更新基座系变换。函数不接收地图对象。
    """
    world_samples = {}
    for site_index, (site, _, _, _) in enumerate(sites):
        for height_index, height in enumerate(heights):
            inverse_site = np.linalg.inv(base_transform(site, height))
            for target_id, views in view_sets.items():
                if target_id not in world_samples:
                    sample = roll_group_samples(views, 45)
                    tiers = np.array([view['tier'] for view in sample])
                    flanges = np.array([view['camera'] @ camera_flange for view in sample])
                    world_samples[target_id] = tiers, flanges
                tiers, flanges = world_samples[target_id]
                yield dict(
                    site_index=site_index,
                    height_index=height_index,
                    target_id=target_id,
                    height=height,
                    tiers=tiers.copy(),
                    flanges_base=inverse_site @ flanges,
                )


def rank_station_candidates_from_evidence(sites, start, view_sets, heights, center,
                                          normal, markers, map_evidence):
    """只根据 adapter 返回的地图命中布尔数组评估并稳定排序站位。

    ``map_evidence`` 与 ``station_map_query_requests`` 的输出顺序一一对应，
    每项含请求元数据和 ``hits``。本函数不加载地图、不调用查询服务。
    """
    expected_count = len(sites) * len(heights) * len(view_sets)
    if len(map_evidence) != expected_count:
        raise ValueError(f'站位地图证据数量不匹配: expected={expected_count}, got={len(map_evidence)}')

    by_site_height = [[[] for _ in heights] for _ in sites]
    expected_order = []
    for site_index in range(len(sites)):
        for height_index, height in enumerate(heights):
            for target_id in view_sets:
                expected_order.append((site_index, height_index, target_id, height))
    for evidence, expected in zip(map_evidence, expected_order):
        actual = (evidence['site_index'], evidence['height_index'],
                  evidence['target_id'], evidence['height'])
        if actual != expected:
            raise ValueError(f'站位地图证据顺序或标识不匹配: expected={expected}, got={actual}')
        tiers = np.asarray(evidence['tiers'])
        hits = np.asarray(evidence['hits'], dtype=bool)
        reach_by_view = np.asarray(evidence['reach_by_view'])
        if (tiers.ndim != 1 or hits.shape != tiers.shape or
                reach_by_view.shape != tiers.shape):
            raise ValueError('站位地图证据的视点层级、命中数组或前伸距离形状不匹配')
        by_site_height[evidence['site_index']][evidence['height_index']].append(
            (tiers, hits, reach_by_view))

    ranked = []
    quality = np.zeros(len(sites))
    unsupported = np.zeros(len(sites), dtype=int)
    reach_quality = np.zeros(len(sites))
    height_hint = np.full(len(sites), float(start[3]))
    for site_index, (site, source, home, offset) in enumerate(sites):
        best = None
        for height_index, height in enumerate(heights):
            missing = 0
            penalty = 0.0
            reach = 0.0
            for tiers, hits, reach_by_view in by_site_height[site_index][height_index]:
                missing += int(not hits.any())
                hit_tiers = np.where(hits, tiers, 30)
                best_index = int(np.argmin(hit_tiers))
                penalty += float(hit_tiers[best_index])
                if hits.any():
                    reach += float(reach_by_view[best_index])
            score = (missing, penalty, abs(height-start[3]))
            if best is None or score < best[0]:
                best = (score, height, missing, penalty, reach)

        _, selected_height, missing, penalty, reach = best
        quality[site_index] = penalty
        unsupported[site_index] = missing
        height_hint[site_index] = selected_height
        reach_quality[site_index] = reach

    for (site, source, home, offset), missing, penalty, reach, selected_height in zip(
            sites, unsupported, quality, reach_quality, height_hint):
        cost = path_cost(np.array([start[:3], site]))
        base_cost = cost['xy_m'] + .15*cost['yaw_rad'] + .50*cost['height_m']
        ranked.append(dict(
            pose=site, source=source, map_unknown_targets=missing,
            map_tier_penalty=penalty, map_flange_reach_m=reach,
            height_hint_m=selected_height,
            lower_cost=[missing, penalty, round(reach / .05), base_cost],
            station_gap_m=float((site[:2]-center) @ normal),
            minimum_target_distance_m=float(min(
                np.linalg.norm(site[:2]-marker[:2, 3]) for marker in markers)),
            station_home=home, base_facing_offset_deg=offset))
    # Python 稳定排序保留同分候选原始提名顺序。
    return sorted(ranked, key=lambda item: tuple(item['lower_cost']))


def rank_station_candidates(sites, start, view_sets, heights, reduction, center, normal,
                            markers, camera_flange, *, base_transform, reachability_query):
    """兼容旧调用形式；新 adapter 应显式生成并查询 ``map_evidence``。"""
    requests = station_map_query_requests(
        sites, view_sets, heights, camera_flange, base_transform=base_transform)
    evidence = []
    for request in requests:
        row = dict(request)
        row['hits'] = reachability_query(reduction, request['flanges_base'])
        row['reach_by_view'] = np.linalg.norm(request['flanges_base'][:, :2, 3], axis=1)
        del row['flanges_base']
        evidence.append(row)
    return rank_station_candidates_from_evidence(
        sites, start, view_sets, heights, center, normal, markers, evidence)
