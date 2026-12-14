"""从已观测标识与相机模型估计遮挡，用于候选排序和保存帧复算。"""
import time

import cv2
import numpy as np


MIN_CENTER_SHIFT_M = .02
MAX_EXTRA_CENTERS = 2
ARRIVAL_BUDGET_S = 40.
_HALF = .025
_CODE_CORNERS = np.array([[-_HALF, _HALF], [_HALF, _HALF],
                          [_HALF, -_HALF], [-_HALF, -_HALF]])


def project_marker(marker, camera, intrinsics, distortion, shape):
    marker = np.asarray(marker)
    local = (marker[:3, 3] + _CODE_CORNERS @ marker[:3, :2].T
             - camera[:3, 3]) @ camera[:3, :3]
    if np.any(local[:, 2] <= .03):
        return None
    uv, _ = cv2.projectPoints(local, np.zeros(3), np.zeros(3), intrinsics, distortion)
    polygon = uv.reshape(4, 2).astype(np.float32)
    center = polygon.mean(axis=0)
    return dict(polygon=polygon, center_px=center, z_m=float(local[:, 2].mean()),
                z_range_m=[float(local[:, 2].min()), float(local[:, 2].max())],
                in_frame=bool(np.all(polygon >= 0) and np.all(polygon < shape[::-1])),
                center_offset_px=float(np.linalg.norm(center - intrinsics[:2, 2])),
                area_px2=float(cv2.contourArea(polygon)),
                min_edge_px=float(np.min(np.linalg.norm(polygon-np.roll(polygon, 1, axis=0), axis=1))))


def overlap_fraction(target, front_polygon):
    if target['area_px2'] < 1.:
        return 0.
    area, _ = cv2.intersectConvexConvex(target['polygon'], front_polygon)
    return float(np.clip(area / target['area_px2'], 0., 1.))


def visibility(mid, observed, camera, intrinsics, distortion, shape):
    target = project_marker(observed[mid]['marker_world'], camera, intrinsics, distortion, shape)
    if target is None:
        return None
    foreground = []
    for other, obs in observed.items():
        if other == mid:
            continue
        front = project_marker(obs['marker_world'], camera, intrinsics, distortion, shape)
        if front is None or front['z_m'] >= target['z_m'] - .02:
            continue
        fraction = overlap_fraction(target, front['polygon'])
        if fraction > 0.:
            foreground.append(dict(id=other, overlap=fraction, z_m=front['z_m']))
    target['foreground'] = sorted(foreground, key=lambda item: -item['overlap'])
    target['overlap'] = max((item['overlap'] for item in foreground), default=0.)
    return target


def alternate_centers(views, mid, observed, camera, intrinsics, distortion, shape, policy,
                      *, deadline=float('inf')):
    """在现有退化阶段内排序；相同光心的滚转仍由原 IK 搜索处理。"""
    origin = camera[:3, 3]
    groups = {}
    for view in views:
        if time.monotonic() >= deadline:
            raise RuntimeError('visual_recovery_deadline')
        position = view['camera'][:3, 3]
        if np.linalg.norm(position - origin) <= MIN_CENTER_SHIFT_M:
            continue
        key = (*np.round(position, 6), int(view['degradation_stage']))
        groups.setdefault(key, []).append(view)

    estimates = {}

    def estimate_center(rolls):
        if time.monotonic() >= deadline:
            raise RuntimeError('visual_recovery_deadline')
        view = rolls[0]
        key = id(rolls)
        if key not in estimates:
            # 原视点几何已检查画面范围，单独记录实际通过 IK 的滚转投影。
            estimates[key] = visibility(mid, observed, view['camera'], intrinsics, distortion, shape)
        return estimates[key]

    def rank(rolls):
        view = rolls[0]
        estimate = estimate_center(rolls)
        shift = float(np.linalg.norm(view['camera'][:3, 3] - origin))
        if estimate is None:
            return (view['degradation_stage'], True, float('inf'), view['tier'])
        # 深度接近或重叠小也不剔除；以光心位移作为动作代价的粗筛。
        score = estimate['overlap'] + .25 * shift + .15 / max(estimate['min_edge_px'], 1.)
        return (view['degradation_stage'], not estimate['in_frame'], score, view['tier'])

    if policy == 'occlusion':
        def by_stage():
            for stage in sorted({key[3] for key in groups}):
                yield from sorted((rolls for key, rolls in groups.items() if key[3] == stage),
                                  key=rank)
        ordered = by_stage()
    else:
        ordered = groups.values()
    selected = []
    for rolls in ordered:
        position = rolls[0]['camera'][:3, 3]
        if any(np.linalg.norm(position - item['center_world']) <= MIN_CENTER_SHIFT_M
               for item in selected):
            continue
        selected.append(dict(center_world=position, views=rolls, estimate=estimate_center(rolls)))
        if len(selected) >= MAX_EXTRA_CENTERS:
            break
    return selected
