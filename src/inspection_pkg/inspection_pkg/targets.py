#!/usr/bin/env python3
"""目标检测：把图像里的目标转成相机系下的 3D 中心点。

支持两类目标（都不需要深度图，利用已知尺寸由 solvePnP 求 3D）：
  chessboard : 棋盘格（用板中心作为目标点）
  aruco      : 单个 ArUco 码（用码中心）

返回 dict: {'type', 'uv'(像素), 'p_cam'(相机系3D, m), 'T_cam_target', 'reproj'}
"""
import cv2
import numpy as np

from inspection_pkg import calibration as calib


def _dict(dict_name):
    if not hasattr(cv2, 'aruco'):
        raise RuntimeError('当前 OpenCV 不含 aruco 模块（需 opencv-contrib）')
    d = getattr(cv2.aruco, dict_name, cv2.aruco.DICT_4X4_50)
    return cv2.aruco.getPredefinedDictionary(d)


def detect_chessboard_center(gray, K, D, cols, rows, square):
    corners = calib.detect_chessboard(gray, cols, rows)
    if corners is None:
        return None
    T, err = calib.target_to_cam(
        corners, calib.board_object_points(cols, rows, square), K, D)
    obj_c = np.array([(cols - 1) * square / 2.0,
                      (rows - 1) * square / 2.0, 0.0, 1.0])
    p_cam = (T @ obj_c)[:3]
    return {'type': 'chessboard', 'uv': corners.mean(axis=0),
            'p_cam': p_cam, 'T_cam_target': T, 'reproj': err}


def detect_aruco_center(img, K, D, dict_name='DICT_4X4_50', marker_id=0,
                        marker_len=0.05):
    d = _dict(dict_name)
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    if hasattr(cv2.aruco, 'ArucoDetector'):
        det = cv2.aruco.ArucoDetector(d)
        corners, ids, _ = det.detectMarkers(gray)
    else:
        corners, ids, _ = cv2.aruco.detectMarkers(gray, d)
    if ids is None or len(ids) == 0:
        return None
    ids_flat = [int(x) for x in ids.flatten()]
    if marker_id is None or int(marker_id) < 0:
        idx = 0                      # 任意标识：取视野里第一个
    else:
        idx = next((k for k, i in enumerate(ids_flat) if i == int(marker_id)), None)
        if idx is None:
            return None
    c = corners[idx].reshape(-1, 2)
    half = marker_len / 2.0
    objp = np.array([[-half, half, 0], [half, half, 0],
                     [half, -half, 0], [-half, -half, 0]], np.float32)
    ok, rvec, tvec = cv2.solvePnP(objp, c.astype(np.float32),
                                  np.asarray(K, np.float64),
                                  np.asarray(D, np.float64).reshape(-1, 1))
    if not ok:
        return None
    R, _ = cv2.Rodrigues(rvec)
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = tvec.reshape(3)
    return {'type': 'aruco', 'id': ids_flat[idx], 'ids': ids_flat,
            'uv': c.mean(axis=0), 'p_cam': tvec.reshape(3),
            'T_cam_target': T, 'reproj': 0.0}


def detect(img, K, D, target_type='chessboard', board=(6, 4, 0.030),
           aruco=('DICT_4X4_50', 0, 0.05)):
    """统一入口。img 为 BGR 图（aruco 用彩色；棋盘格内部转灰度）。"""
    if target_type == 'none':
        return None
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
    if target_type == 'chessboard':
        return detect_chessboard_center(gray, K, D, board[0], board[1], board[2])
    if target_type == 'aruco':
        return detect_aruco_center(img, K, D, aruco[0], aruco[1], aruco[2])
    raise RuntimeError(f'未知目标类型: {target_type}')


def tool_offset_from_pixel_error(du, dv, Z, K, R_tool_cam, gain=1.0):
    """像素误差 -> 工具坐标系平移量(m)。

    du,dv : 目标像素 - 期望像素（+x 向右，+y 向下）
    Z     : 目标在相机系的深度(m)
    K     : 内参 3x3
    R_tool_cam : 相机系 -> 工具系的旋转（3x3）

    推导：目标在相机系 X = du/fx*Z, Y = dv/fy*Z；把目标移到画面中心需要
    相机朝目标方向平移相同的量（相机平移 +X 会让目标在画面中向左移），故
    Δcam = (+du/fx*Z, +dv/fy*Z, 0)。
    """
    fx, fy = float(K[0, 0]), float(K[1, 1])
    d_cam = np.array([du / fx * Z, dv / fy * Z, 0.0]) * float(gain)
    d_tool = np.asarray(R_tool_cam, np.float64) @ d_cam
    return d_tool, d_cam
