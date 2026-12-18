"""RM65 关节种子归一化、限位余量和排序代价。"""

import numpy as np


def normalize_seed(seed, current, limits):
    """在给定关节限位内归一化六轴种子，并为首末轴选择最近等价角。"""
    seed = np.asarray(seed, dtype=float).copy()
    if seed.shape != (6,) or not np.isfinite(seed).all():
        return None
    limits = np.asarray(limits, dtype=float)
    current = np.asarray(current, dtype=float)
    for joint in (0, 5):
        equivalents = [seed[joint] + 2*np.pi*turn for turn in range(-2, 3)]
        equivalents = [value for value in equivalents
                       if limits[joint, 0] <= value <= limits[joint, 1]]
        if not equivalents:
            return None
        seed[joint] = min(equivalents, key=lambda value: abs(value-current[joint]))
    if np.any(seed < limits[:, 0]) or np.any(seed > limits[:, 1]):
        return None
    return seed


def limit_margin(seed, limits):
    """返回六个关节中最小的归一化限位余量。"""
    limits = np.asarray(limits, dtype=float)
    span = limits[:, 1] - limits[:, 0]
    normalized = np.minimum(seed-limits[:, 0], limits[:, 1]-seed) / span
    return float(np.min(normalized))


def seed_score(seed, current, limits, weights, margin_weight):
    """结合当前关节距离与限位余量计算种子排序分数。"""
    joint_distance = float(np.linalg.norm((seed-current) * weights))
    return joint_distance - margin_weight*limit_margin(seed, limits)


def singularity_penalty(frames, origins):
    """用给定机械臂模型的关节轴数据计算雅可比最小奇异值倒数。"""
    endpoint = frames[-1][:3, 3]
    columns = []
    for index, origin in enumerate(origins):
        joint_frame = frames[index] @ origin
        axis = joint_frame[:3, 2]
        point = joint_frame[:3, 3]
        columns.append(np.r_[np.cross(axis, endpoint-point), axis])
    minimum_singular_value = float(np.linalg.svd(np.column_stack(columns), compute_uv=False)[-1])
    return 1. / max(minimum_singular_value, 1e-3)


def symmetric_limit_margin(joints, limits):
    """返回最小归一化余量，关节居中为 1，达到对称限位为 0。"""
    return min(1.0 - abs(float(joints[i])) / limits[i] for i in range(6))


def symmetric_limit_margin_array(joints, limits):
    """计算仿真关节数组的对称限位余量，任一关节为 NaN 时传播 NaN。"""
    return np.min(1.0 - np.abs(joints) / limits)


def pick_ik_solution(solutions, limits, *, hard_margin, min_margin, mode,
                     preferred_dq):
    """用固定基座巡检的关节限位与位移排序规则选择已有 IK 解。"""
    if not solutions:
        return None
    candidates = []
    for joints, dq in solutions:
        if any(abs(float(joints[i])) > limits[i] - hard_margin for i in range(6)):
            continue
        margin = symmetric_limit_margin(joints, limits)
        if margin < min_margin:
            continue
        candidates.append((margin, float(dq), joints))
    if not candidates:
        return None
    if mode == 'dq':
        margin, dq, joints = min(candidates, key=lambda item: item[1])
    else:
        # 优先在关节变化量可接受的解中比较余量，余量相同时取变化量较小的解。
        near = [item for item in candidates if item[1] <= preferred_dq] or candidates
        margin, dq, joints = max(near, key=lambda item: (round(item[0], 3), -item[1]))
    return joints, dq, margin
