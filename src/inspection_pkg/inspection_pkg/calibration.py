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

from inspection_core import calibration_geometry
from inspection_core.perception_geometry import board_object_points
from inspection_core.transforms import matrix_to_quaternion as _matrix_to_quaternion
from inspection_core.transforms import quaternion_to_matrix as _quaternion_to_matrix


# ---------------------------------------------------------------- 标定板
# 保留 calibration 旧导入路径；棋盘格点阵生成在 inspection_core 实现。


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


# 旧标定入口继续接收原参数，数值计算由巡检核心提供。
def quality(T_tool_cam, samples):
    """返回标定板在基座坐标系下的最大平移和姿态偏差。"""
    return calibration_geometry.quality(T_tool_cam, samples)


def per_sample_errors(T_tool_cam, samples):
    """返回每个样本相对参考样本的偏差及重投影误差。"""
    return calibration_geometry.per_sample_errors(T_tool_cam, samples)


def filter_outliers(samples, T_tool_cam, t_thresh=0.01, r_thresh=2.0):
    """返回满足平移和姿态阈值的样本索引及逐样本偏差。"""
    return calibration_geometry.filter_outliers(samples, T_tool_cam, t_thresh, r_thresh)


# ------------------------------------------- 棋盘格 180° 顺序歧义自动处理
def flip_target_pose(T, cols, rows, square):
    """返回棋盘格角点顺序翻转 180° 对应的位姿。"""
    return calibration_geometry.flip_target_pose(T, cols, rows, square)


def sample_variants(sample, cols, rows, square):
    """返回该样本的原始位姿与另一种角点顺序对应的位姿。"""
    return calibration_geometry.sample_variants(sample, cols, rows, square)


def resolve_ambiguity(samples, cols, rows, square, method='tsai',
                      t_thresh=0.015, r_thresh=3.0):
    """保留旧标定入口；组合搜索委托核心，OpenCV 手眼求解仍留在本模块。"""
    return calibration_geometry.resolve_ambiguity(
        samples, cols, rows, square, hand_eye, method, t_thresh, r_thresh
    )


# ------------------------------------------------- 位姿/四元数工具（公共）
def matrix_to_quaternion(R):
    """保留旧标定入口，具体旋转矩阵换算由纯核心实现。"""
    return _matrix_to_quaternion(np.asarray(R, np.float64))


def quaternion_to_matrix(x, y, z, w):
    """保留旧标定入口和 NumPy 返回类型。"""
    return np.asarray(_quaternion_to_matrix(x, y, z, w), np.float64)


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
