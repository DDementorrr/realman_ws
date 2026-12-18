"""按调用方关节顺序整理和简化关节路径采样。"""

import math

import numpy as np


def ordered_joint_positions(names, positions, joint_order):
    """按显式关节顺序排列名称/位置输入，并跳过未请求的额外关节。"""
    if len(names) != len(positions) or len(set(names)) != len(names):
        raise ValueError('Invalid joint names/positions')
    if len(set(joint_order)) != len(joint_order):
        raise ValueError('Joint order must not contain duplicates')

    named_positions = dict(zip(names, positions))
    ordered = np.array([named_positions[name] for name in joint_order], dtype=float)
    if ordered.shape != (len(joint_order),) or not np.isfinite(ordered).all():
        raise ValueError('Finite joint positions required')
    return ordered


def _joint_vector(positions, joint_order):
    """复制并校验已按 joint_order 排列的有限位置向量。"""
    if len(set(joint_order)) != len(joint_order):
        raise ValueError('Joint order must not contain duplicates')
    joints = np.asarray(positions, dtype=float)
    if joints.shape != (len(joint_order),) or not np.isfinite(joints).all():
        raise ValueError('Joint vector must match joint_order and contain finite values')
    return joints.copy()


def dense_joint_path(start, points, joint_order, max_step):
    """在线段间插值，使相邻采样点每个关节的最大变化不超过 max_step。"""
    start = _joint_vector(start, joint_order)
    path = [start.copy()]
    for point in points:
        goal = _joint_vector(point, joint_order)
        count = max(1, math.ceil(float(np.max(abs(goal - start))) / max_step))
        path.extend(np.linspace(start, goal, count + 1)[1:])
        start = goal
    return path


def turning_points(start, points, joint_order, tolerance=1e-8):
    """删除容差内重复点和同向共线点，保留拐弯及反向路径段。"""
    path = [_joint_vector(start, joint_order)]
    for point in points:
        joints = _joint_vector(point, joint_order)
        if np.max(abs(joints - path[-1])) <= tolerance:
            continue
        path.append(joints)
        while len(path) >= 3:
            first, middle, last = path[-3:]
            direction = last - first
            length_squared = float(direction @ direction)
            if length_squared <= tolerance * tolerance:
                break
            fraction = float((middle - first) @ direction / length_squared)
            error = np.max(abs(middle - (first + fraction * direction)))
            if not 0 <= fraction <= 1 or error > tolerance:
                break
            path.pop(-2)
    return path
