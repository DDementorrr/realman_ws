"""移动巡检视点搜索的限额、延后候选和初值选择。"""

from collections import Counter

import numpy as np

from .joint_seed_metrics import symmetric_limit_margin_array


class ViewSearchBudget:
    """按降级阶段独立计数和计时，时钟由调用方提供。"""

    def __init__(self, *, max_views, view_budget_s, first_stage_max_views, first_stage_budget_s, now):
        self.max_views = max_views
        self.view_budget_s = view_budget_s
        self.first_stage_max_views = min(max_views, first_stage_max_views)
        self.first_stage_budget_s = min(view_budget_s, first_stage_budget_s)
        self.counts = Counter()
        self.started = {}
        self.now = now

    def view_limit(self, stage):
        return self.first_stage_max_views if stage == 0 else self.max_views

    def admit(self, stage):
        if self.counts[stage] >= self.view_limit(stage):
            return False
        self.started.setdefault(stage, self.now())
        self.counts[stage] += 1
        return not self.expired(stage)

    def expired(self, stage):
        limit_s = self.first_stage_budget_s if stage == 0 else self.view_budget_s
        return self.now() - self.started[stage] > limit_s


def preview_roll_groups(views, budget):
    """分层预览只消耗数量限额，每层保留首次遇到的视点。"""
    groups = {}
    counts = Counter()
    for view in views:
        stage = int(view['degradation_stage'])
        if counts[stage] >= budget.view_limit(stage):
            continue
        counts[stage] += 1
        groups.setdefault(int(view['tier']), []).append(view)
    return groups


def roll_search_order(views, primary_counts, *, cross_roll_enabled, pruned):
    """标出需要先尝试已通过几何检查的解，再搜索下一视点的边界。"""
    pending_tier = None
    counts = {}
    for view in views:
        tier = int(view['tier'])
        roll_index = counts.get(tier, 0)
        counts[tier] = roll_index + 1
        tier_changed = pending_tier is not None and tier != pending_tier
        reached_fallback = (pruned and pending_tier == tier and
                            roll_index == primary_counts.get(tier, 0))
        yield view, tier, cross_roll_enabled and (tier_changed or reached_fallback)
        pending_tier = tier


def view_seed_sources(seeds, current, neighbor_rolls, roll_deg, config, *,
                      max_ik_per_roll, normalize, score):
    """在地图查询完成后选出本视点的初值，保持旧排序和去重规则。"""
    if not config.get('enabled', False):
        sources = [(normalize(current, current), 'current')]
        sources.extend((normalize(seed, current), 'rm4d') for seed in seeds[:-2])
        sources.append((normalize(seeds[-1], current), 'zero'))
        return [(seed, source) for seed, source in sources if seed is not None], None

    sources = [(seed, 'rm4d') for seed in seeds[:-2]]
    if config.get('neighbor_roll') and neighbor_rolls:
        current_roll = float(roll_deg)
        _, neighbor_seed = min(
            neighbor_rolls,
            key=lambda item: abs((item[0]-current_roll+180.) % 360.-180.))
        sources.append((neighbor_seed.copy(), 'neighbor_roll'))
    if config.get('include_current', True):
        sources.append((current.copy(), 'current'))
    if config.get('include_zero', True):
        sources.append((np.zeros(6), 'zero'))
    priority = config.get('source_priority', [])
    source_order = {source: index for index, source in enumerate(priority)}
    sources.sort(key=lambda item: source_order.get(item[1], len(source_order)))
    dedup_eps = float(config.get('dedup_eps_rad', .05))
    weights = np.asarray(config.get('joint_weights', np.ones(6)), dtype=float)
    if weights.shape != (6,) or np.any(weights <= 0):
        raise ValueError('seed_pool.joint_weights must contain six positive values')
    unique_sources = []
    for seed, source in sources:
        seed = normalize(seed, current)
        if seed is None:
            continue
        if any(np.linalg.norm((seed - old_seed) * weights) <= dedup_eps
               for old_seed, _ in unique_sources):
            continue
        unique_sources.append((seed, source))
    margin_weight = float(config.get('margin_weight', .2))
    rm4d_scores = [score(seed, current, weights, margin_weight)
                   for seed, source in unique_sources if source == 'rm4d']
    prescore = min(rm4d_scores) if rm4d_scores else None
    unique_sources.sort(key=lambda item: (
        source_order.get(item[1], len(source_order)),
        score(item[0], current, weights, margin_weight)))
    max_requests = max(1, int(max_ik_per_roll))
    return unique_sources[:max_requests], prescore


def view_joint_metrics(joints, current, gate, *, joint_limits):
    """计算两个降级门槛使用的指标，包含边界等号。"""
    margin = float(symmetric_limit_margin_array(joints, joint_limits))
    distance = float(np.max(np.abs(joints-current)))
    dq_limit, margin_limit = gate
    return margin, distance, distance > dq_limit or margin < margin_limit


def view_solution_cost(distance, margin, singularity, weights):
    """用已验证解的指标计算分项代价和总分。"""
    cost = dict(joint_distance=distance, joint_margin=1.-margin,
                singularity=singularity, clearance_penalty=0.)
    total = (float(weights.get('joint_distance', 1.0))*cost['joint_distance'] +
             float(weights.get('joint_margin', .25))*cost['joint_margin'] +
             float(weights.get('singularity', .02))*cost['singularity'] +
             float(weights.get('clearance', 0.))*cost['clearance_penalty'])
    return total, cost
