"""纯数据上的移动巡检候选分组。"""
import numpy as np
from inspection_core.mobile_geometry import wrap_angle


def geometric_fallback_candidates(center_xy, normal_xy, tangent_xy, *,
                                  lateral_offsets_m=(-0.24, -0.12, 0.0, 0.12, 0.24),
                                  standoff_distances_m=(0.70, 0.78, 0.86, 0.94, 1.00),
                                  quantization_m=0.05):
    """按现有网格规则生成几何回退站位提名及其量化键。

    返回值保留横向偏移外层、间距内层的原始遍历顺序。函数不去重，
    由调用方用既有 ``setdefault`` 规则与 RM4D 提名合并。
    """
    center = np.asarray(center_xy, dtype=float)
    normal = np.asarray(normal_xy, dtype=float)
    tangent = np.asarray(tangent_xy, dtype=float)
    candidates = []
    for lateral_offset_m in lateral_offsets_m:
        for gap_m in standoff_distances_m:
            xy = center + float(gap_m) * normal + float(lateral_offset_m) * tangent
            key = tuple(np.round(xy / quantization_m).astype(int))
            candidates.append((key, xy, float(gap_m), float(lateral_offset_m)))
    return candidates


def station_pose_candidates(sites_xy, markers, center, normal, tangent,
                            zero_home, mounting_yaw, limits, *,
                            target_keepout_m, gap_min_m, gap_max_m,
                            tangent_limit_m, facing_offsets_deg=(0., -90., 90., 180.)):
    """按既有几何门槛为平面提名生成站位姿态和 Home 种子。

    逐条 yield 几何拒绝或待环境查询的候选，以保留输入顺序和调用方记录顺序。
    函数不查询底盘碰撞。每项是字典，``candidate`` 项可交给 adapter 检查场景，
    ``rejected`` 项包含原有拒绝原因及记录字段。
    """
    for xy, source in sites_xy.values():
        gap = (xy-center) @ normal
        min_target_distance = min(
            float(np.linalg.norm(xy-marker[:2, 3])) for marker in markers
        )
        if min_target_distance < target_keepout_m:
            yield dict(status='rejected', reason=f'target_keepout_{target_keepout_m:g}m', xy=xy,
                       source=source, minimum_target_distance_m=min_target_distance)
            continue
        if (not gap_min_m <= gap <= gap_max_m or
                abs((xy-center) @ tangent) > tangent_limit_m):
            yield dict(status='rejected', reason='outside_observed_standoff_window',
                       xy=xy, source=source)
            continue

        face = np.arctan2(*(center-xy)[::-1])
        for offset_deg in facing_offsets_deg:
            site = np.r_[xy, wrap_angle(face+np.deg2rad(offset_deg))]
            station_home = zero_home.copy()
            station_home[0] = wrap_angle(-np.deg2rad(offset_deg)-mounting_yaw)
            if np.any(np.abs(station_home) > limits):
                yield dict(status='rejected', reason='home_joint_limit', site=site,
                           source=source, station_home=station_home)
                continue
            yield dict(status='candidate', site=site, source=source,
                       station_home=station_home, facing_offset_deg=offset_deg)


def nomination_groups(observed, *, neighbor_distance_m):
    """按标记平面位置形成邻域提名组，后续覆盖仍需真实可达性检查。

    ``observed`` 的键为目标编号，值中 ``marker_world`` 是目标的 4x4
    世界位姿矩阵。分组只生成供规划器试探的顺序，不构成任务分配结论。
    """
    # 每次都从最小目标编号开始，避免 set 的遍历顺序改变提名结果。
    groups = []
    pending = set(observed)
    while pending:
        group = [min(pending)]
        pending.remove(group[0])
        # 连锁邻近目标会并入同一组。该组是候选搜索顺序，不是最终覆盖分配。
        for marker_id in group:
            xy = observed[marker_id]["marker_world"][:2, 3]
            nearby = sorted(
                other for other in pending
                if np.linalg.norm(observed[other]["marker_world"][:2, 3] - xy)
                <= neighbor_distance_m
            )
            group.extend(nearby)
            pending.difference_update(nearby)
        groups.append(group)
    return groups


def nomination_groups_nearest_start(observed, pending, start_xy, *, neighbor_distance_m):
    """将邻域提名组按离当前站位最近的目标排序。

    该函数只决定仿真规划器尝试候选组的先后次序，不判断站位碰撞、目标覆盖、
    IK 或机械臂路径。分组内目标位置仍使用 ``marker_world`` 的世界系平移。
    """
    pending_observations = {target_id: observed[target_id] for target_id in pending}
    groups = nomination_groups(
        pending_observations,
        neighbor_distance_m=neighbor_distance_m,
    )
    start = np.asarray(start_xy, dtype=float)
    groups.sort(
        key=lambda group: min(
            np.linalg.norm(observed[target_id]["marker_world"][:2, 3] - start)
            for target_id in group
        )
    )
    return groups


def station_target_order(observed, pending, group, station_xy, *, nearby_distance_m=1.5):
    """计算候选站位到目标的平面距离，并生成该站的目标尝试顺序。

    提名组成员按距离排序，组外目标只有在仍待完成且落入给定半径时才追加。
    返回全部观测目标的距离字典和有序目标编号。该函数不表示目标可见或可达，
    调用方仍需逐项查询环境、逆解和连续机械臂路径。
    """
    # 沿用调用方的数值类型，避免把 float32 输入提升为 float64 后改变边界比较。
    station = np.asarray(station_xy)
    distances = {
        target_id: float(np.linalg.norm(
            station - observation["marker_world"][:2, 3]
        ))
        for target_id, observation in observed.items()
    }
    group_ids = set(group)
    ordered_group = sorted(group, key=distances.get)
    nearby_pending = sorted(
        (target_id for target_id in pending
         if target_id not in group_ids and distances[target_id] <= nearby_distance_m),
        key=distances.get,
    )
    return distances, ordered_group + nearby_pending
