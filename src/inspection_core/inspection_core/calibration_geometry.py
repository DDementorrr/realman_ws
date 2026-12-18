"""手眼标定的样本一致性评估与棋盘格位姿候选计算。"""

import itertools

import numpy as np


def quality(T_tool_cam, samples):
    """标定板在 base 下的离散度：平移最大偏差(m)、姿态最大偏差(deg)。

    参考样本取"平移最接近中位数"的那个，避免选中离群点当基准。
    """
    Ts = [np.asarray(s['T_base_tool'], np.float64) @ T_tool_cam
          @ np.asarray(s['T_cam_target'], np.float64) for s in samples]
    tr = np.array([M[:3, 3] for M in Ts])
    t_med = np.median(tr, axis=0)
    ref = int(np.argmin(np.linalg.norm(tr - t_med, axis=1)))
    t_err = float(np.max(np.linalg.norm(tr - tr[ref], axis=1)))
    R0 = Ts[ref][:3, :3]
    ang = []
    for M in Ts:
        Rrel = R0.T @ M[:3, :3]
        c = np.clip((np.trace(Rrel) - 1.0) / 2.0, -1.0, 1.0)
        ang.append(float(np.degrees(np.arccos(c))))
    return {'t_max_err_m': t_err, 'r_max_err_deg': float(np.max(ang)),
            'samples': len(samples)}


def per_sample_errors(T_tool_cam, samples):
    """逐样本偏差（相对稳健参考样本）：[(idx, 平移偏差m, 姿态偏差deg, 重投影px)]"""
    Ts = [np.asarray(s['T_base_tool'], np.float64) @ T_tool_cam
          @ np.asarray(s['T_cam_target'], np.float64) for s in samples]
    tr = np.array([M[:3, 3] for M in Ts])
    ref = int(np.argmin(np.linalg.norm(tr - np.median(tr, axis=0), axis=1)))
    R0 = Ts[ref][:3, :3]
    out = []
    for i, M in enumerate(Ts):
        dt = float(np.linalg.norm(tr[i] - tr[ref]))
        Rrel = R0.T @ M[:3, :3]
        c = np.clip((np.trace(Rrel) - 1.0) / 2.0, -1.0, 1.0)
        dr = float(np.degrees(np.arccos(c)))
        out.append((i, dt, dr, float(samples[i].get('reproj_err_px', 0.0))))
    return out


def filter_outliers(samples, T_tool_cam, t_thresh=0.01, r_thresh=2.0):
    """按逐样本偏差剔除离群样本，返回 (inliers 索引列表, 偏差列表)。"""
    errs = per_sample_errors(T_tool_cam, samples)
    keep = [i for i, dt, dr, _ in errs if dt <= t_thresh and dr <= r_thresh]
    return keep, errs


# ------------------------------------------- 棋盘格 180° 顺序歧义自动处理
def flip_target_pose(T, cols, rows, square):
    """同一物理板位姿的"角点顺序翻转 180°"假设。

    物点顺序反转等价于 P' = M·P + b（M=Rz(π)，b=[(cols-1)s,(rows-1)s,0]）；
    由 T'·P' = T·P 得 R' = R·M，t' = t + R·b。
    """
    T = np.asarray(T, np.float64)
    M = np.array([[-1.0, 0, 0], [0, -1.0, 0], [0, 0, 1.0]])
    b = np.array([(cols - 1) * square, (rows - 1) * square, 0.0])
    R0 = T[:3, :3]
    T2 = np.eye(4)
    T2[:3, :3] = R0 @ M
    T2[:3, 3] = T[:3, 3] + R0 @ b
    return T2


def sample_variants(sample, cols, rows, square):
    """返回该样本的两种假设 [正常, 翻转180°]。"""
    T = np.asarray(sample['T_cam_target'], np.float64)
    if sample.get('T_cam_target_alt') is not None:
        return [T, np.asarray(sample['T_cam_target_alt'], np.float64)]
    return [T, flip_target_pose(T, cols, rows, square)]

def resolve_ambiguity(samples, cols, rows, square, solve_hand_eye, method='tsai',
                      t_thresh=0.015, r_thresh=3.0):
    """搜索棋盘格角点 180 度顺序歧义，并迭代筛选手眼标定内点。

    ``solve_hand_eye`` 由调用方注入，接收 ``(samples, method)`` 并返回
    ``(T_tool_cam, quality)``。核心负责组合搜索和一致性判断，手眼求解留在适配层。
    """
    n = len(samples)
    if n < 4:
        raise RuntimeError('歧义求解至少需要 4 个样本')
    V = [sample_variants(s, cols, rows, square) for s in samples]

    def calc(T, i, j):
        return (np.asarray(samples[i]['T_base_tool'], np.float64) @ T @ V[i][j])

    def dev(Ta, Tb):
        dt = float(np.linalg.norm(Ta[:3, 3] - Tb[:3, 3]))
        Rrel = Ta[:3, :3].T @ Tb[:3, :3]
        c = np.clip((np.trace(Rrel) - 1) / 2, -1, 1)
        return dt, float(np.degrees(np.arccos(c)))

    def best_variant(T, i, ref):
        bd = None
        for j in (0, 1):
            dt, dr = dev(calc(T, i, j), ref)
            s = dt + dr * 0.001
            if bd is None or s < bd[0]:
                bd = (s, j, dt, dr)
        return bd

    best = None
    for seed in itertools.combinations(range(n), 3):
        for assign in itertools.product([0, 1], repeat=3):
            sub = []
            for k in range(3):
                s = dict(samples[seed[k]])
                s['T_cam_target'] = V[seed[k]][assign[k]]
                sub.append(s)
            try:
                T, _ = solve_hand_eye(sub, method)
            except Exception:  # noqa: BLE001
                continue
            ref = np.mean([calc(T, seed[k], assign[k]) for k in range(3)], axis=0)
            inl = []
            for i in range(n):
                bd = best_variant(T, i, ref)
                if bd[2] < t_thresh and bd[3] < r_thresh:
                    inl.append(i)
            if best is None or len(inl) > len(best['inliers']):
                best = {'T': T, 'inliers': inl, 'seed': seed, 'assign': assign}
    if best is None:
        raise RuntimeError('未找到可行解（样本太少或噪声过大）')

    # 迭代精算：用当前解的"板在 base 下位姿"作参考，为每条样本选假设，再精算
    T = best['T']
    ref = np.mean([calc(T, best['seed'][k], best['assign'][k]) for k in range(3)],
                  axis=0)
    flips = [best_variant(T, i, ref)[1] for i in range(n)]
    inliers = best['inliers'][:]
    errors = []
    for _ in range(3):
        sub = []
        for i in inliers:
            s = dict(samples[i])
            s['T_cam_target'] = V[i][flips[i]]
            sub.append(s)
        if len(sub) < 3:
            raise RuntimeError('内点不足（<3），建议重新采集')
        T, _ = solve_hand_eye(sub, method)
        ref = np.mean([calc(T, i, flips[i]) for i in inliers], axis=0)
        flips, inliers, errors = [], [], []
        for i in range(n):
            bd = best_variant(T, i, ref)
            flips.append(bool(bd[1]))
            errors.append((i, bd[2], bd[3],
                           float(samples[i].get('reproj_err_px', 0.0))))
            if bd[2] < t_thresh and bd[3] < r_thresh:
                inliers.append(i)
    if len(inliers) < 3:
        raise RuntimeError('内点不足（<3），建议重新采集')
    sub = []
    for i in inliers:
        s = dict(samples[i])
        s['T_cam_target'] = V[i][flips[i]]
        sub.append(s)
    T, _ = solve_hand_eye(sub, method)
    ref = np.mean([calc(T, i, flips[i]) for i in inliers], axis=0)
    errors = [(i, dev(calc(T, i, flips[i]), ref)[0],
               dev(calc(T, i, flips[i]), ref)[1],
               float(samples[i].get('reproj_err_px', 0.0))) for i in range(n)]
    quality = {'t_max_err_m': max(e[1] for e in errors if e[0] in inliers),
               'r_max_err_deg': max(e[2] for e in errors if e[0] in inliers),
               'samples': len(inliers)}
    return {'T': T, 'quality': quality, 'flips': flips,
            'inliers': inliers, 'errors': errors}
