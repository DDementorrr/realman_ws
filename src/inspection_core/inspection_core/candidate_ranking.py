"""纯数据上的候选排序与分层抽样。"""

import numpy as np
from scipy.spatial.transform import Rotation


def candidate_sort_key(candidate, map_name=None):
    """生成冻结候选池使用的稳定排序键。

    地图命中标志只用于在同一几何分数下优先排序，不会据此删除候选。
    ``candidate_id`` 作为最终键，保持相同输入的顺序可复现。
    """
    geometry_score = float(candidate['geometry_score'])
    candidate_id = candidate['candidate_id']
    if map_name is None:
        return geometry_score, candidate_id
    return not bool(candidate[f'{map_name}_hit']), geometry_score, candidate_id


def roll_group_samples(views, group_count):
    """按质量层级顺序截取视点组，保留组内原始顺序。"""
    groups = {}
    for view in views:
        groups.setdefault(int(view['tier']), []).append(view)
    samples = []
    for tier in sorted(groups)[:group_count]:
        samples.extend(groups[tier])
    return samples


def match_current_view(measured_camera, views, selected_stage, *,
                       position_tolerance_m=0.001,
                       rotation_tolerance_rad=np.deg2rad(0.5)):
    """检查实测相机位姿是否仍匹配所选降级阶段中的视点。

    位姿矩阵使用同一坐标系，平移单位为米。此函数只决定能否复用视点，
    不验证观测帧新鲜度、图像质量、逆解或后续机械臂路径。
    """
    camera = np.asarray(measured_camera, dtype=float)
    matching = []
    for view in views:
        if int(view['degradation_stage']) != int(selected_stage):
            continue
        candidate_camera = np.asarray(view['camera'], dtype=float)
        position_error = float(np.linalg.norm(
            camera[:3, 3] - candidate_camera[:3, 3]
        ))
        relative_rotation = camera[:3, :3] @ candidate_camera[:3, :3].T
        rotation_error = float(Rotation.from_matrix(relative_rotation).magnitude())
        if (position_error <= position_tolerance_m and
                rotation_error <= rotation_tolerance_rad):
            matching.append((position_error, rotation_error, view))

    if not matching:
        return None, 'current_pose_outside_selected_view_tolerance'
    # min 对相同误差保持首个输入项，沿用旧实现的稳定行为。
    best = min(matching, key=lambda item: (item[0], item[1]))
    return best[2], 'current_pose_still_valid'


def select_alternate_centers(views, camera_position, estimate_center, *,
                             expired, policy, minimum_center_shift_m,
                             maximum_centers):
    """按已有投影估计选择不同光心的恢复视点组。

    ``estimate_center`` 由视觉适配层提供，可在需要排序时惰性查询投影结果；
    ``expired`` 由调用方提供时限判断。此处只负责位置分组、稳定排序和近邻去重。
    返回值保持 ``center_world``、``views`` 和 ``estimate`` 三个字段。
    """
    origin = np.asarray(camera_position)
    groups = {}
    for view in views:
        if expired():
            raise RuntimeError('visual_recovery_deadline')
        position = view['camera'][:3, 3]
        if np.linalg.norm(position - origin) <= minimum_center_shift_m:
            continue
        key = (*np.round(position, 6), int(view['degradation_stage']))
        groups.setdefault(key, []).append(view)

    estimates = {}

    def estimate_group(rolls):
        if expired():
            raise RuntimeError('visual_recovery_deadline')
        key = id(rolls)
        if key not in estimates:
            estimates[key] = estimate_center(rolls[0])
        return estimates[key]

    def rank(rolls):
        estimate = estimate_group(rolls)
        position = rolls[0]['camera'][:3, 3]
        shift = float(np.linalg.norm(position - origin))
        if estimate is None:
            return (rolls[0]['degradation_stage'], True, float('inf'), rolls[0]['tier'])
        score = (estimate['overlap'] + .25 * shift
                 + .15 / max(estimate['min_edge_px'], 1.))
        return (rolls[0]['degradation_stage'], not estimate['in_frame'],
                score, rolls[0]['tier'])

    if policy == 'occlusion':
        def by_stage():
            for stage in sorted({key[3] for key in groups}):
                yield from sorted(
                    (rolls for key, rolls in groups.items() if key[3] == stage),
                    key=rank,
                )
        ordered = by_stage()
    else:
        ordered = groups.values()

    selected = []
    for rolls in ordered:
        position = rolls[0]['camera'][:3, 3]
        if any(np.linalg.norm(position - item['center_world']) <= minimum_center_shift_m
               for item in selected):
            continue
        selected.append(dict(center_world=position, views=rolls,
                             estimate=estimate_group(rolls)))
        if len(selected) >= maximum_centers:
            break
    return selected
