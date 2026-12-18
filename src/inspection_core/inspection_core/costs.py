"""环境无关的分段运动代价计算。"""
import numpy as np


def path_cost(path):
    """汇总世界路径中的平面距离、偏航角变化和竖直变化。

    每个点前 3 个值依次为 x/y [m] 和 yaw [rad]。存在第 4 列时，
    将其作为竖直坐标 [m]。时间估计和运动约束由上层结合环境参数计算。
    """
    # 这里只汇总路径几何量，不假设底盘速度、加速度或停稳时间。
    path = np.asarray(path)
    delta = np.diff(path, axis=0)
    return dict(
        xy_m=float(np.linalg.norm(delta[:, :2], axis=1).sum()),
        yaw_rad=float(np.abs(delta[:, 2]).sum()),
        height_m=float(np.abs(delta[:, 3]).sum()) if path.shape[1] > 3 else 0.0,
    )
