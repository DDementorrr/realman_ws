"""基于调用方路径代价结果的站内目标顺序搜索。"""


def route(pending, home, goals, edge, *, time_first, initial=None):
    """按固定目标构型逐段选择顺序，并在最后检查回撤路径。

    ``edge`` 由调用方提供，负责规划并验证相邻构型间的运动路径。
    本函数只使用已验证边的 ``duration_s`` 排序，不代表路径安全检查。
    """
    pending = list(pending)
    current = home if initial is None else initial
    segments = []
    visited = []
    while pending:
        choices = []
        for target in pending if time_first else pending[:1]:
            segment = edge(current, goals[target], target)
            if segment is not None:
                choices.append((segment['duration_s'], target, segment))
        if not choices:
            return dict(accepted=False, order=visited, unassigned=pending, arm_segments=segments)
        _, target, segment = min(choices, key=lambda item: (item[0], item[1]))
        segment['from'] = visited[-1] if visited else 'transport'
        segment['to'] = target
        segments.append(segment)
        visited.append(target)
        pending.remove(target)
        current = goals[target]

    retreat = edge(current, home, None)
    if retreat is None:
        return dict(accepted=False, order=visited, unassigned=[], arm_segments=segments, reason='retreat')
    retreat.update({'from': visited[-1], 'to': 'transport'})
    segments.append(retreat)
    return dict(accepted=True, order=visited, unassigned=[], arm_segments=segments,
                predicted_arm_s=sum(segment['duration_s'] for segment in segments))
