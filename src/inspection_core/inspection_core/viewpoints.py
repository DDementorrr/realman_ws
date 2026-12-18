"""相机视点候选的纯几何与搜索规则。

输入的目标位置、相机位置和齐次变换都使用机械臂基座坐标系。长度单位为米，
倾角、方位角和滚转角使用度。调用方负责 IK、碰撞和实际拍摄质量检查。
"""
import numpy as np


CAMERA_ROLL_DEG = (0.0, 90.0, 180.0, 270.0)


def fixed_base_search_stages(joint_delta_limit, joint_margin_min, aim_deviations):
    """依次返回固定基座三阶段的 (光轴偏角序列, 最大关节变化, 最小限位余量)。"""
    # 先保持光轴居中，第二档只放宽关节变化和限位余量，第三档才使用配置的偏角。
    return (
        ((0.0,), joint_delta_limit, joint_margin_min),
        ((0.0,), joint_delta_limit * 1.3, max(0.02, joint_margin_min * 0.5)),
        (aim_deviations, joint_delta_limit * 1.5, 0.02),
    )


def refinement_tilts(tilt_deg):
    """依次给出原倾角两侧的半步精修候选，向下截断至零度。"""
    return max(0.0, tilt_deg - 5.0), max(0.0, tilt_deg + 5.0)


def view_azimuths(tilt_deg, az_step_deg):
    """零倾角时各方位重合，其余倾角从零度起按步长遍历。"""
    return (0,) if tilt_deg == 0 else range(0, 360, az_step_deg)


def view_solution_score(residual_px, distance_m, preferred_distance_m, tilt_deg,
                        roll_deg, joint_margin, joint_delta):
    """构造固定基座视点候选的既有字典序评分键。

    输入已由调用方计算。该键不负责候选生成、限位筛选或 IK 查询；Python
    元组排序用于保留档内优先级和相同分数时的稳定输入顺序。
    """
    return (residual_px, abs(distance_m - preferred_distance_m), tilt_deg,
            abs(roll_deg), -joint_margin, joint_delta)


def meets_view_standoff(distance_m, minimum_distance_m, tolerance_m):
    """按调用方给定的下限和数值容差判断相机到目标的斜距。"""
    return float(distance_m) >= float(minimum_distance_m) - float(tolerance_m)


def marker_axes(marker, camera, rotation):
    """建立标记表面朝向观察相机的正交局部坐标轴。"""
    normal = np.asarray(rotation, float)[:, 2].copy()
    normal /= np.linalg.norm(normal)
    # 标记检测的法向可能朝向背面，统一翻转到相机所在半空间。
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


def observed_marker_geometry(camera_world, target_position_camera,
                             target_rotation_camera):
    """将相机系目标观测转成基座系标记位置、观测距离和局部坐标轴。

    输入变换来自调用方已有的 TF/视觉估计。这里不读取传感器，也不判断观测质量。
    返回 ``(marker_base, distance, normal, up, axis_1, axis_2)``。
    """
    camera_position = camera_world[:3, 3].copy()
    camera_rotation = camera_world[:3, :3].copy()
    marker_base = camera_position + camera_rotation @ np.asarray(
        target_position_camera, np.float64)
    distance = float(np.linalg.norm(camera_position - marker_base))
    marker_rotation_base = camera_rotation @ target_rotation_camera
    axes = marker_axes(marker_base, camera_position, marker_rotation_base)
    return marker_base, distance, *axes


def camera_pose_to_link6(camera_base, link6_camera):
    """根据手眼变换将基座系相机位姿换算为 Link6 目标位姿。

    此函数只执行矩阵求逆与相乘。调用方负责坐标系标定以及后续的可达性、
    逆运动学、碰撞和路径检查。
    """
    return np.asarray(camera_base) @ np.linalg.inv(link6_camera)


def camera_pose(M, D, tilt, az, aim_dev, roll, m_up, n_dir, a1, a2):
    """构造一个目标相机位姿，角度参数均以度表示。"""
    th, ph, ad = np.radians([tilt, az, aim_dev])
    # 以表面法向为中心，在切平面内按倾角和方位角偏转观察方向。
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
    # 相机光学 Z 轴指向目标的反方向，Y 轴取图像向下，保持右手坐标系。
    y = -up
    x = np.cross(y, z)
    R = np.column_stack([x, y, z])
    cr, sr = np.cos(np.radians(roll)), np.sin(np.radians(roll))
    T = np.eye(4)
    T[:3, :3] = R @ np.array([[cr, -sr, 0.], [sr, cr, 0.], [0., 0., 1.]])
    T[:3, 3] = M + D*nd
    return T


def rolled_camera_pose(camera, roll_deg):
    """绕相机自身光轴滚转，保持相机中心和观察方向不变。"""
    angle = np.radians(float(roll_deg))
    cosine, sine = np.cos(angle), np.sin(angle)
    local_roll = np.array([[cosine, -sine, 0., 0.],
                           [sine, cosine, 0., 0.],
                           [0., 0., 1., 0.],
                           [0., 0., 0., 1.]])
    return np.asarray(camera, dtype=float) @ local_roll


def view_distance_step_groups(distance_n, *, start=0):
    """依次生成距离步数及其方向组。

    第零步对应首选距离，后续每步先近后远。已单独加入首选距离的调用方从第 1 步开始。
    """
    for step in range(start, distance_n + 1):
        yield step, (1,) if step == 0 else (-1, 1)


def candidate_tiers(marker, camera, rotation, preferred=.55,
                    aims=(0., 2., 5., 10., 20., 30.),
                    tilts=(0., 10., 20., 30., 45., 60.),
                    rolls=CAMERA_ROLL_DEG, distance_step=.05, distance_n=3,
                    az_step=45):
    """按视点质量分层生成候选。

    先尝试目标正视和首选距离，再逐档增加观察偏角、距离变化和倾斜。
    每一档中的候选仍需由外层完成视线、IK、限位、碰撞和路径检查。
    当前距离筛选沿用固定基座巡检的 0.4 至 0.7 米范围。
    """
    normal, up, a1, a2 = marker_axes(marker, camera, rotation)
    distances = [preferred]
    for step, signs in view_distance_step_groups(distance_n, start=1):
        delta = step * distance_step
        distances.extend(preferred - delta if sign < 0 else preferred + delta for sign in signs)
    for aim in aims:
        for distance in distances:
            if distance < .4-1e-9 or distance > .7+1e-9:
                continue
            for tilt in tilts:
                tier = []
                for az in view_azimuths(tilt, az_step):
                    for roll in rolls:
                        tier.append(dict(distance_m=distance, tilt_deg=tilt,
                            az_deg=az, aim_deg=aim, roll_deg=roll,
                            camera=camera_pose(marker, distance, tilt, az, aim,
                                               roll, up, normal, a1, a2)))
                yield tier


def rotation_between(a, b):
    """把向量 a 旋到 b 的最小旋转矩阵。"""
    a = np.asarray(a, np.float64)
    b = np.asarray(b, np.float64)
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    c = float(np.dot(a, b))
    if c > 1.0 - 1e-9:
        return np.eye(3)
    if c < -1.0 + 1e-9:
        ax = np.array([1.0, 0.0, 0.0])
        if abs(a[0]) > 0.9:
            ax = np.array([0.0, 1.0, 0.0])
        ax = ax - a * float(np.dot(a, ax))
        ax = ax / np.linalg.norm(ax)
        K = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
        return np.eye(3) + 2.0 * K @ K
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K * (1.0 / (1.0 + c))
