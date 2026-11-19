"""实机与仿真共用的相机视点几何，单位米/度；输入为基座系视觉观测。
"""
import numpy as np


CAMERA_ROLL_DEG = (0.0, 90.0, 180.0, 270.0)


def marker_axes(marker, camera, rotation):
    normal = np.asarray(rotation, float)[:, 2].copy()
    normal /= np.linalg.norm(normal)
    if np.dot(normal, np.asarray(camera)-marker) < 0:
        normal *= -1
    up = np.asarray(rotation, float)[:, 1].copy()
    up -= normal*np.dot(up, normal)
    up /= np.linalg.norm(up)
    a1 = np.cross(normal, [0., 0., 1.])
    if np.linalg.norm(a1) < 1e-6:
        a1 = np.cross(normal, [0., 1., 0.])
    a1 /= np.linalg.norm(a1)
    return normal, up, a1, np.cross(normal, a1)


def camera_pose(M, D, tilt, az, aim_dev, roll, m_up, n_dir, a1, a2):
    th, ph, ad = np.radians([tilt, az, aim_dev])
    nd = np.cos(th)*n_dir + np.sin(th)*(np.cos(ph)*a1+np.sin(ph)*a2)
    nd /= np.linalg.norm(nd)
    z = -nd
    if abs(ad) > 1e-9:
        perp = np.cross(nd, [0., 0., 1.])
        if np.linalg.norm(perp) < 1e-6:
            perp = np.cross(nd, [0., 1., 0.])
        perp /= np.linalg.norm(perp)
        z = np.cos(ad)*z+np.sin(ad)*perp
        z /= np.linalg.norm(z)
    up = m_up - np.dot(m_up, z)*z
    if np.linalg.norm(up) < 1e-6:
        up = a1 - np.dot(a1, z)*z
    up /= np.linalg.norm(up)
    y = -up
    x = np.cross(y, z)
    R = np.column_stack([x, y, z])
    cr, sr = np.cos(np.radians(roll)), np.sin(np.radians(roll))
    T = np.eye(4)
    T[:3, :3] = R @ np.array([[cr, -sr, 0.], [sr, cr, 0.], [0., 0., 1.]])
    T[:3, 3] = M + D*nd
    return T


def rolled_camera_pose(camera, roll_deg):
    """Rotate a complete camera pose around its own optical axis."""
    angle = np.radians(float(roll_deg))
    cosine, sine = np.cos(angle), np.sin(angle)
    local_roll = np.array([[cosine, -sine, 0., 0.],
                           [sine, cosine, 0., 0.],
                           [0., 0., 1., 0.],
                           [0., 0., 0., 1.]])
    return np.asarray(camera, dtype=float) @ local_roll


def candidate_tiers(marker, camera, rotation, preferred=.55,
                    aims=(0., 2., 5., 10., 20., 30.),
                    tilts=(0., 10., 20., 30., 45., 60.),
                    rolls=CAMERA_ROLL_DEG, distance_step=.05, distance_n=3,
                    az_step=45):
    """按居中、距离、倾斜逐档退化；档内遍历方位和滚转。拍摄距离限定0.4至0.7米。
    """
    normal, up, a1, a2 = marker_axes(marker, camera, rotation)
    distances = [preferred]
    for i in range(1, distance_n+1):
        distances += [preferred-i*distance_step, preferred+i*distance_step]
    for aim in aims:
        for distance in distances:
            if distance < .4-1e-9 or distance > .7+1e-9:
                continue
            for tilt in tilts:
                tier = []
                for az in ([0] if tilt == 0 else range(0, 360, az_step)):
                    for roll in rolls:
                        tier.append(dict(distance_m=distance, tilt_deg=tilt,
                            az_deg=az, aim_deg=aim, roll_deg=roll,
                            camera=camera_pose(marker, distance, tilt, az, aim,
                                               roll, up, normal, a1, a2)))
                yield tier
