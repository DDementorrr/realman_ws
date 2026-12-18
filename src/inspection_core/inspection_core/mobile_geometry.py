"""环境无关的平面角度和移动基座坐标变换。"""

import numpy as np
from scipy.spatial.transform import Rotation


def wrap_angle(angle_rad):
    """将弧度角折回 ``[-pi, pi)``。"""
    return (angle_rad + np.pi) % (2*np.pi) - np.pi


def rotation_2d(yaw_rad):
    """构造绕竖直轴旋转对应的二维旋转矩阵。"""
    cosine, sine = np.cos(yaw_rad), np.sin(yaw_rad)
    return np.array([[cosine, -sine], [sine, cosine]])


def planar_base_transform(site, height_m):
    """由世界系 ``[x, y, yaw]`` 和基座高度构造 4x4 齐次变换。"""
    result = np.eye(4)
    result[:2, :2] = rotation_2d(site[2])
    result[:3, 3] = [site[0], site[1], height_m]
    return result


def pose_errors(actual, target):
    """计算两个同坐标系齐次变换的平移误差（米）和旋转误差（弧度）。"""
    position_error = float(np.linalg.norm(actual[:3, 3] - target[:3, 3]))
    relative_rotation = target[:3, :3] @ actual[:3, :3].T
    rotation_error = float(Rotation.from_matrix(relative_rotation).magnitude())
    return position_error, rotation_error
