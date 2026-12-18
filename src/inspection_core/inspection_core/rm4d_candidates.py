"""RM4D 降维可达地图的候选站位换算。"""

import numpy as np

from inspection_core.mobile_geometry import rotation_2d


def inverse_xy(reduction, flange, height):
    """由末端法兰位姿反查 RM4D 地图中可用的底盘平面位置。

    ``reduction`` 由外层负责加载并验证。返回点仅用于候选筛选，仍需
    由调用方检查底盘碰撞、逆解、机械臂路径和相机可见性。
    """
    adjusted = flange.copy()
    adjusted[2, 3] -= height
    try:
        z_idx, theta_idx, _, _ = reduction.get_indices_for_ee_pose(
            np.block([[adjusted[:3, :3], np.array([[0.], [0.], [adjusted[2, 3]]])], [adjusted[3:]]]))
    except IndexError:
        return np.empty((0, 2))
    indices = np.argwhere(reduction.map[z_idx, theta_idx])
    canonical = reduction.xy_limits[0] + (indices+.5)*reduction.voxel_res
    axis = flange[:2, 2]
    return canonical @ rotation_2d(np.arctan2(axis[1], axis[0])).T + flange[:2, 3]


def forward_hits(reduction, flanges):
    """判断一组法兰位姿是否命中降维地图的可达栅格。"""
    pos = flanges[..., :3, 3]
    axis = flanges[..., :3, 2]
    yaw = np.arctan2(axis[..., 1], axis[..., 0])
    yaw = np.where(np.linalg.norm(axis[..., :2], axis=-1) > 1e-8, yaw,
                   np.arctan2(pos[..., 1], pos[..., 0]))
    cosine, sine = np.cos(yaw), np.sin(yaw)
    scaled_xy = np.stack((-cosine*pos[..., 0]-sine*pos[..., 1],
                          sine*pos[..., 0]-cosine*pos[..., 1]), axis=-1)
    xy = np.floor((scaled_xy-reduction.xy_limits[0])/reduction.voxel_res).astype(int)
    z_idx = np.floor((pos[..., 2]-reduction.z_limits[0])/reduction.voxel_res).astype(int)
    theta = np.minimum(reduction.n_bins_theta-1,
                       (np.arccos(np.clip(axis[..., 2], -1, 1))/reduction.theta_res).astype(int))
    size = reduction.map.shape
    valid = (z_idx >= 0) & (z_idx < size[0]) & np.all((xy >= 0) & (xy < size[2]), axis=-1)
    hits = np.zeros(valid.shape, dtype=bool)
    hits[valid] = reduction.map[z_idx[valid], theta[valid], xy[..., 0][valid], xy[..., 1][valid]]
    return hits
