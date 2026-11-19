#!/usr/bin/env python3
"""手眼标定数学与标定板工具（eye-in-hand）。

坐标系约定
----------
- base_frame : base_link（机械臂基座）
- tool_frame : tool0（末端法兰）
- cam_frame  : 彩色光心相机系（camera_color_optical_frame）

样本：每个样本记录
  T_base_tool : 该姿态下 base←tool（tf 直接给）
  T_cam_target: 该姿态下 cam←标定板（solvePnP 给，目标在相机系）
标定目标：T_tool_cam（相机系→末端系，cv2.calibrateHandEye 的输出 X = T_gripper←cam）

不变性（质量评估依据）：无论机械臂走什么姿态，标定板在 base 下的位姿应恒定：
  T_base_target = T_base_tool · T_tool_cam · T_cam_target
"""
import os

import cv2
import numpy as np
import yaml


# ---------------------------------------------------------------- 标定板
def board_object_points(cols, rows, square):
    """棋盘格内角点的物点（z=0 平面，单位 m）。"""
    pts = np.zeros((rows * cols, 3), np.float32)
    pts[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    return pts * float(square)


def detect_chessboard(gray, cols, rows):
    """检测棋盘格内角点，返回 (N,2) float64 或 None。"""
    if hasattr(cv2, 'findChessboardCornersSB'):
        ok, corners = cv2.findChessboardCornersSB(gray, (cols, rows))
        if ok:
            return corners.reshape(-1, 2).astype(np.float64)
    ok, corners = cv2.findChessboardCorners(gray, (cols, rows), None)
    if not ok:
        return None
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3)
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
    return corners.reshape(-1, 2).astype(np.float64)


# ---------------------------------------------------------------- 位姿求解
def target_to_cam(corners, objp, K, D):
    """solvePnP：标定板在相机系下的位姿 T_cam_target 与重投影误差(px)。"""
    ok, rvec, tvec = cv2.solvePnP(
        objp, corners.astype(np.float32), np.asarray(K, np.float64),
        np.asarray(D, np.float64).reshape(-1, 1))
    if not ok:
        raise RuntimeError('solvePnP 失败')
    R, _ = cv2.Rodrigues(rvec)
    proj, _ = cv2.projectPoints(objp, rvec, tvec, K, D)
    err = float(np.sqrt(np.mean(np.sum(
        (proj.reshape(-1, 2) - corners) ** 2, axis=1))))
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = tvec.reshape(3)
    return T, err


# ---------------------------------------------------------------- 手眼标定
def hand_eye(samples, method='tsai'):
    """samples: [{'T_base_tool': 4x4, 'T_cam_target': 4x4}, ...]
    返回 (T_tool_cam 4x4, 质量字典)。"""
    if not hasattr(cv2, 'calibrateHandEye'):
        raise RuntimeError('当前 OpenCV 没有 calibrateHandEye（需 opencv>=4.1）')
    if len(samples) < 3:
        raise RuntimeError('样本不足：至少 3 个（建议 10~16 个）')
    methods = {
        'tsai': cv2.CALIB_HAND_EYE_TSAI,
        'park': cv2.CALIB_HAND_EYE_PARK,
        'horaud': cv2.CALIB_HAND_EYE_HORAUD,
        'andreff': cv2.CALIB_HAND_EYE_ANDREFF,
        'daniilidis': cv2.CALIB_HAND_EYE_DANIILIDIS,
    }
    m = methods.get(str(method).lower(), cv2.CALIB_HAND_EYE_TSAI)
    Rg, tg, Rt, tt = [], [], [], []
    for s in samples:
        Tbt = np.asarray(s['T_base_tool'], np.float64)
        Tct = np.asarray(s['T_cam_target'], np.float64)
        Rg.append(Tbt[:3, :3])
        tg.append(Tbt[:3, 3].reshape(3, 1))
        Rt.append(Tct[:3, :3])
        tt.append(Tct[:3, 3].reshape(3, 1))
    R, t = cv2.calibrateHandEye(Rg, tg, Rt, tt, method=m)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t.reshape(3)
    return T, quality(T, samples)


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


def resolve_ambiguity(samples, cols, rows, square, method='tsai',
                      t_thresh=0.015, r_thresh=3.0):
    """在内角点行列皆为偶数（如 6x4）时的 180° 顺序歧义下做一致性求解。

    返回 dict: T, quality, flips(list[bool]), inliers(list[int]), errors
    """
    import itertools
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
                T, _ = hand_eye(sub, method)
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
        T, _ = hand_eye(sub, method)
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
    T, _ = hand_eye(sub, method)
    ref = np.mean([calc(T, i, flips[i]) for i in inliers], axis=0)
    errors = [(i, dev(calc(T, i, flips[i]), ref)[0],
               dev(calc(T, i, flips[i]), ref)[1],
               float(samples[i].get('reproj_err_px', 0.0))) for i in range(n)]
    quality = {'t_max_err_m': max(e[1] for e in errors if e[0] in inliers),
               'r_max_err_deg': max(e[2] for e in errors if e[0] in inliers),
               'samples': len(inliers)}
    return {'T': T, 'quality': quality, 'flips': flips,
            'inliers': inliers, 'errors': errors}


# ------------------------------------------------- 位姿/四元数工具（公共）
def matrix_to_quaternion(R):
    """旋转矩阵 -> (x, y, z, w)"""
    m = np.asarray(R, np.float64)
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        s = np.sqrt(tr + 1.0) * 2
        w, x = 0.25 * s, (m[2, 1] - m[1, 2]) / s
        y, z = (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = np.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        w, x = (m[2, 1] - m[1, 2]) / s, 0.25 * s
        y, z = (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s
    elif m[1, 1] > m[2, 2]:
        s = np.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        w, x = (m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s
        y, z = 0.25 * s, (m[1, 2] + m[2, 1]) / s
    else:
        s = np.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        w, x = (m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s
        y, z = (m[1, 2] + m[2, 1]) / s, 0.25 * s
    return float(x), float(y), float(z), float(w)


def quaternion_to_matrix(x, y, z, w):
    """(x, y, z, w) -> 旋转矩阵"""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def matrix_from_transform(ts):
    """tf2 TransformStamped -> 4x4 齐次矩阵"""
    tr, q = ts.transform.translation, ts.transform.rotation
    T = np.eye(4)
    T[:3, :3] = quaternion_to_matrix(q.x, q.y, q.z, q.w)
    T[:3, 3] = [tr.x, tr.y, tr.z]
    return T


# ---------------------------------------------------------------- 存取
def _mat_to_list(M):
    return [[float(x) for x in row] for row in np.asarray(M, np.float64)]


def load_yaml(path, default=None):
    if not os.path.exists(path):
        return default
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def save_yaml(path, data):
    path = os.path.abspath(path)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w', encoding='utf-8') as f:
        yaml.safe_dump(data, f, allow_unicode=True, sort_keys=False)
    os.replace(tmp, path)
    return path


def save_samples(path, samples):
    return save_yaml(path, {
        'count': len(samples),
        'samples': [{'T_base_tool': _mat_to_list(s['T_base_tool']),
                     'T_cam_target': _mat_to_list(s['T_cam_target']),
                     'reproj_err_px': float(s.get('reproj_err_px', 0.0))}
                    for s in samples]})


def load_samples(path):
    data = load_yaml(path, {}) or {}
    out = []
    for s in data.get('samples', []):
        out.append({'T_base_tool': np.array(s['T_base_tool'], np.float64),
                    'T_cam_target': np.array(s['T_cam_target'], np.float64),
                    'reproj_err_px': float(s.get('reproj_err_px', 0.0))})
    return out


def save_result(path, T_tool_cam, quality_dict, method, board, tf_parent, tf_child,
                T_tf=None):
    import datetime
    tf = {'parent': tf_parent, 'child': tf_child, 'static': True}
    if T_tf is not None:
        tf['matrix'] = _mat_to_list(T_tf)
    return save_yaml(path, {
        'hand_eye': {
            'T_tool_cam': _mat_to_list(T_tool_cam),
            'method': method,
            'samples': quality_dict.get('samples'),
            't_max_err_m': quality_dict.get('t_max_err_m'),
            'r_max_err_deg': quality_dict.get('r_max_err_deg'),
            'calibrated_at': datetime.datetime.now().isoformat(timespec='seconds'),
        },
        'board': board,
        'tf': tf,
    })
