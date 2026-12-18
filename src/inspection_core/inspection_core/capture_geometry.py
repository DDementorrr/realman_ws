"""拍摄用的相机位姿、反馈比较与深度显示数据计算。"""
import math

import numpy as np


# 沿用 Gazebo 巡检运行和离线评分的反馈匹配阈值。
CAMERA_POSITION_TOLERANCE_M = 0.01
CAMERA_ORIENTATION_TOLERANCE_DEG = 2.0
JOINT_FEEDBACK_TOLERANCE_RAD = 0.02


def compare_camera_feedback(planned_view, capture):
    """比较计划视点与拍摄反馈，返回匹配结果、位置误差（米）和角度误差（度）。"""
    expected = np.asarray(planned_view['camera_world'], dtype=float)
    observed = np.asarray(capture['observation']['camera_world'], dtype=float)
    if expected.shape != (4, 4) or observed.shape != (4, 4):
        return False, None, None

    position_error = float(np.linalg.norm(expected[:3, 3] - observed[:3, 3]))
    relative_rotation = expected[:3, :3].T @ observed[:3, :3]
    # 限制余弦的范围，避免浮点舍入使反余弦超出定义域。
    cosine = float(np.clip((np.trace(relative_rotation) - 1.0) / 2.0, -1.0, 1.0))
    orientation_error = math.degrees(math.acos(cosine))
    planned_joints = np.asarray(planned_view['q'], dtype=float)
    measured_joints = np.asarray(capture['observation']['q'], dtype=float)
    if planned_joints.shape != (6,) or measured_joints.shape != (6,):
        return False, position_error, orientation_error

    joint_error = float(np.max(np.abs(planned_joints - measured_joints)))
    matches = (position_error <= CAMERA_POSITION_TOLERANCE_M and
               orientation_error <= CAMERA_ORIENTATION_TOLERANCE_DEG and
               joint_error <= JOINT_FEEDBACK_TOLERANCE_RAD)
    return matches, position_error, orientation_error


def aim_camera_at(target, distance, up=np.array([0., 0., 1.])):
    """沿基座原点到目标的射线设置相机光学坐标系。"""
    z_axis = target / np.linalg.norm(target)
    y_down = -up + np.dot(up, z_axis) * z_axis
    if np.linalg.norm(y_down) < 1e-6:
        # 视线近似平行于参考上方向时，改用基座的 Y 轴作为参考。
        up = np.array([0., 1., 0.])
        y_down = -up + np.dot(up, z_axis) * z_axis
    y_down /= np.linalg.norm(y_down)
    x_right = np.cross(y_down, z_axis)
    x_right /= np.linalg.norm(x_right)
    camera = np.eye(4)
    camera[:3, :3] = np.column_stack((x_right, y_down, z_axis))
    camera[:3, 3] = target - distance * z_axis
    return camera


def depth_display_indices(depth, encoding):
    """将 0.25 至 3 米固定范围映射到 8 位索引，并返回有效像素掩码。"""
    raw = np.asarray(depth)
    if encoding == '16UC1':
        # 毫米图像以 0 和 uint16 最大值表示无效深度。
        meters = raw.astype(np.float32) * .001
        valid = (raw > 0) & (raw < 65535)
    elif encoding == '32FC1':
        meters = raw.astype(np.float32)
        valid = np.isfinite(meters) & (meters > 0)
    else:
        raise ValueError('深度单位未定义: ' + encoding)
    indices = np.clip((np.where(valid, meters, 0) - .25) * 255 / 2.75,
                      0, 255).astype(np.uint8)
    return indices, valid
