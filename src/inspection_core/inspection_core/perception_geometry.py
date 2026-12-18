"""与图像检测和 ROS 状态无关的相机几何计算。"""
import numpy as np


def board_object_points(cols, rows, square):
    """生成棋盘格内角点的三维坐标，棋盘位于 z=0 平面，单位为米。"""
    points = np.zeros((rows * cols, 3), np.float32)
    points[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2)
    return points * float(square)


def square_marker_object_points(side_m, *, dtype=np.float32):
    """按 ArUco 的角点检测顺序生成正方形标记四角，中心位于原点。

    返回顺序为左上、右上、右下、左下，平面位于 z=0。检测器和 PnP 调用由
    外层处理，本函数只维护标记边长到三维物点的数值换算。
    """
    half = float(side_m) / 2.0
    return np.array([[-half, half, 0.0], [half, half, 0.0],
                     [half, -half, 0.0], [-half, -half, 0.0]], dtype=dtype)


def tool_offset_from_pixel_error(du, dv, depth_m, camera_matrix,
                                 rotation_tool_camera, gain=1.0):
    """把像素误差换算为相机系和工具系下的平移量。

    相机平移方向与目标在图像上的移动方向相反，因此将目标移向期望
    像素位置时，使用 ``du/fx`` 和 ``dv/fy`` 对应的正相机平移。
    时间戳、深度有效性、TF 更新和单步运动限幅由调用方负责。
    """
    focal_x = float(camera_matrix[0, 0])
    focal_y = float(camera_matrix[1, 1])
    offset_camera = np.array([
        du / focal_x * depth_m,
        dv / focal_y * depth_m,
        0.0,
    ]) * float(gain)
    offset_tool = np.asarray(rotation_tool_camera, np.float64) @ offset_camera
    return offset_tool, offset_camera


def alignment_tool_offset(du, dv, depth_m, camera_matrix, rotation_tool_camera,
                          gain=1.0, target_distance_m=0.0, max_step_m=float('inf')):
    """计算固定基座对齐步长，并对工具系位移做范数限幅。

    返回限幅后的工具系位移和未限幅的相机系位移。深度滤波、TF 查询、
    跟踪模式的额外限幅与机械臂动作由调用方负责。
    """
    offset_tool, offset_camera = tool_offset_from_pixel_error(
        du, dv, depth_m, camera_matrix, rotation_tool_camera, gain)
    if target_distance_m > 0.0:
        # 相机光轴 +Z 指向前方，按当前深度与目标距离差修正前进量。
        depth_step = (depth_m - target_distance_m) * gain
        offset_camera = offset_camera + np.array([0.0, 0.0, depth_step])
        offset_tool = np.asarray(rotation_tool_camera, np.float64) @ offset_camera

    magnitude = float(np.linalg.norm(offset_tool))
    if magnitude > max_step_m:
        offset_tool = offset_tool * (max_step_m / magnitude)
    return offset_tool, offset_camera


def filter_alignment_depth(depth_m, previous_m):
    """对相邻深度估计做低通滤波，超过 5 cm 的变化直接采用新值。"""
    if previous_m is None or abs(depth_m - previous_m) > 0.05:
        return depth_m
    return 0.7 * previous_m + 0.3 * depth_m


def pixel_error_from_uv(pixel_uv, camera_matrix, desired_u=-1.0, desired_v=-1.0):
    """按调用方相机内参中心计算像素偏差，非负目标值按轴独立覆盖中心。"""
    center_u = desired_u if desired_u >= 0 else float(camera_matrix[0, 2])
    center_v = desired_v if desired_v >= 0 else float(camera_matrix[1, 2])
    error = np.array([pixel_uv[0] - center_u, pixel_uv[1] - center_v])
    return error, (center_u, center_v)
