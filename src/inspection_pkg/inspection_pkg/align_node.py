#!/usr/bin/env python3
"""视觉闭环节点 (align_node)：拍照 -> 算目标偏差 -> 机械臂工具系微调 -> 复拍。

服务（/inspection/vision/ 下）：
  measure              Trigger : 只测量：返回目标当前像素偏差/深度/所需工具系偏移，不动机器人
  align_to_target      Trigger : 闭环对准：迭代平移直到目标落到画面指定点（默认中心）
  selfcheck_tool_frame Trigger : 自检"控制器工具系"与 TF 的 Link6 是否一致
                                 （发 +2cm 工具系 z 偏移，比较 TF 实测位移，再退回原位）

参数：
  target_type      chessboard | aruco | none
  board_cols/board_rows/square_size        棋盘格参数
  aruco_dict/aruco_id/aruco_len            ArUco 参数
  camera_topic / camera_info_topic         相机话题
  base_frame/tool_frame/cam_optical_frame  坐标系名
  desired_u/desired_v  期望目标落点（默认 -1 表示画面中心）
  tol_px          收敛阈值（像素，默认 8）
  max_iters       最大迭代次数（默认 6）
  gain            步长增益（默认 0.8，过大易震荡）
  speed           运动速度百分比（默认 30）
  settle_time     每步稳定等待（默认 0.6s）
  move_timeout    单次运动等待超时（默认 30s）
"""
import threading
import threading as _threading
import time

import numpy as np
from inspection_pkg.inspection_safety import meets_view_standoff
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from geometry_msgs.msg import Pose
from sensor_msgs.msg import Image, CameraInfo, JointState
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from rm_ros_interfaces.msg import Movejp, Movej
from geometry_msgs.msg import PoseStamped
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import PositionIKRequest, RobotState
from tf2_ros import Buffer, TransformListener

from inspection_pkg import calibration as calib
from inspection_pkg import targets
from inspection_pkg.viewpoints import CAMERA_ROLL_DEG, camera_pose, marker_axes, rolled_camera_pose

MOVEJ_CMD = '/rm_driver/movej_cmd'
MOVEJ_RESULT = '/rm_driver/movej_result'
MOVEJP_CMD = '/rm_driver/movej_p_cmd'
MOVEJP_RESULT = '/rm_driver/movej_p_result'
TCP_POSE_TOPIC = '/rm_driver/udp_arm_position'


# 真机关节限位(rad)，来自 rm_description/urdf/rm_65.urdf
JOINT_LIMITS = [3.1, 2.268, 2.355, 3.1, 2.233, 6.28]


class AlignNode(Node):
    def __init__(self):
        super().__init__('align_node')
        self._io = MutuallyExclusiveCallbackGroup()
        self._srv = MutuallyExclusiveCallbackGroup()
        p = self.declare_parameter
        p('target_type', 'chessboard')
        p('board_cols', 6)
        p('board_rows', 4)
        p('square_size', 0.030)
        p('aruco_dict', 'DICT_4X4_50')
        p('aruco_id', -1)   # -1=任意标识（自动识别并报告ID）
        p('aruco_len', 0.05)
        p('camera_topic', '/camera/color/image_raw')
        p('camera_info_topic', '/camera/color/camera_info')
        # C1: 单色流兜底——彩色流停更时自动改用 infra1(实测28Hz零抖动)做检测
        p('use_fallback_cam', True)
        p('camera_topic_fallback', '/camera/infra1/image_rect_raw')
        p('camera_info_topic_fallback', '/camera/infra1/camera_info')
        p('cam_optical_frame_fallback', 'camera_infra1_optical_frame')
        p('base_frame', 'base_link')
        p('tool_frame', 'Link6')
        p('cam_optical_frame', 'camera_color_optical_frame')
        p('desired_u', -1.0)
        p('desired_v', -1.0)
        p('tol_px', 1.0)
        p('max_iters', 20)
        p('target_distance_m', 0.0)   # >0 时闭环会把相机-目标距离压到这个值(米)
        p('dist_tol_m', 0.01)         # 距离容差 ±1cm
        p('gain', 0.4)
        p('speed', 20)
        p('max_step_m', 0.04)
        p('min_step_m', 0.0005)   # 最小步长 0.5mm，避免无限微动
        p('img_stale_s', 1.0)     # 图像超过该秒数未更新即视为陈旧
        p('ik_jump_limit', 1.5)   # IK 跳转允许的最大关节变化(rad)
        p('ik_pick', 'margin')    # 选解准则: margin=限位余量最大优先(推荐) / dq=关节变化最小
        p('ik_margin_min', 0.10)  # 可接受的最小限位余量(低于此值直接淘汰)
        p('ik_avoid_collisions', False)
        p('hard_joint_margin_deg', 0.0)
        p('ik_dq_pref', 0.60)     # 选解偏好：优先在此关节变化内挑余量最大的解
        p('tcp_pos_tol', 0.02)    # 末端位置到位容差(m)：实测落点误差~40mm，2mm 不现实
        p('tcp_rot_tol', 0.0175)  # 末端姿态到位容差(rad, ≈1.0°)
        # --- plan_best_pose：统一"最优位姿"求解 ---
        p('plan_pref_dist', 0.55)         # 偏好距离(m)，相机到目标斜距
        p('plan_min_dist', 0.40)          # 相机到码心斜距硬下限(m)
        p('plan_max_dist', 0.70)          # 相机到码心斜距硬上限(m)
        p('plan_dist_steps', 0.05)        # 距离档间隔(m)
        p('plan_dist_n', 3)               # 距离档数(向远/近各展开)
        p('plan_tilts_deg', [0.0, 10.0, 20.0, 30.0, 45.0, 60.0])  # 倾斜阶梯(优先放松)
        p('plan_az_step', 45.0)           # 方位角步长
        p('plan_rolls_deg', [0.0, 30.0, -30.0])
        p('plan_upright', True)           # 优先"码上=画面上"(扶正)
        p('plan_joint_limit', 2.0)        # 单次跳转允许的最大关节变化(rad)
        p('plan_margin_min', 0.10)        # 限位余量下限
        p('plan_aim_devs_deg', [0.0, 2.0, 5.0, 10.0, 20.0, 30.0])  # 降级：光轴偏离码心的角度
        p('plan_ik_timeout', 3.0)
        p('plan_solver_timeout', 0.05)
        p('plan_snapshot_file', '')
        p('plan_model_file', '')
        p('plan_discrete_wrist', False)
        p('plan_discrete_camera_roll', False)
        p('plan_max_ik', 1500)             # 单次规划最多 IK 调用次数(硬预算,防止卡死)
        p('plan_time_budget', 180.0)      # 单次规划最长时间(秒,硬预算)
        p('plan_refine', True)            # 局部精修(A6)
        p('plan_execute', True)           # False=只规划不运动(调试)
        p('plan_report_dir', str(__import__('pathlib').Path.home() / 'realman_ws/data/inspection/photos'))
        p('capture_dir', str(__import__('pathlib').Path.home() / 'realman_ws/data/inspection/photos'))   # capture 服务输出目录
        # --- 跳转法(直接解算"码居中"的目标位姿)，用于增量修不动的大偏角目标 ---
        p('goto_iters', 3)                              # 跳转法最大轮数
        p('goto_tilts_deg', [0.0, 10.0, 20.0, 30.0])    # 允许的接近倾斜角
        p('goto_rolls_deg', [0.0, 30.0, -30.0])         # 允许的滚转(0=画面不歪)
        p('goto_jump_limit', 2.0)                       # 跳转允许的最大关节变化(rad)
        p('goto_good_dq', 0.35)                         # 找到这么小的关节变化就提前结束搜索
        p('goto_ik_timeout', 3.0)                       # 单个 IK 查询超时
        p('track_rate', 2.0)          # 保持居中(track)刷新率 Hz
        p('track_deadband_px', 2.0)   # 居中死区：偏差小于此值不动，防抖
        p('track_lost_timeout', 3.0)  # 目标丢失多久后自动停止 track (s)
        p('track_max_step_m', 0.02)   # track 单步最大平移 2cm
        p('joint_step_max', 0.03)     # 关节空间单步上限 (rad)
        p('jac_damping', 0.02)        # 阻尼最小二乘系数，抑制过冲
        p('jac_probe_delta', 0.05)    # 雅可比辨识探测幅度 (rad)
        p('jac_joints', [0, 1, 2, 3, 4])   # 参与辨识的关节下标(0基)
        p('joint_settle_tol', 0.002)  # 关节静止判定阈值 (rad)
        p('use_moveit_ik', True)      # 用 MoveIt /compute_ik 做笛卡尔小步(推荐)
        p('approach_step_m', 0.03)    # 逼近时每步前进(米)
        p('approach_step_rad', 0.02)  # (回退用)关节增量
        p('approach_joint', 1)        # 用于逼近的关节下标(0基)，默认 joint2
        p('approach_max_steps', 40)   # 旧步进模式的最大步数
        p('approach_iters', 5)        # 直接解算-执行的闭环轮数
        p('approach_joint_limit', 0.60)  # 单步允许的最大关节变化(rad)，防大重构/翻转
        p('approach_search_step', 0.03)  # 不可达时按此步长后退搜索(米)
        p('approach_rolls_deg', [0.0, 30.0, -30.0, 60.0, -60.0, 90.0, -90.0])  # 绕光轴滚动尝试
        p('approach_center_tol_px', 12.0)  # 逼近过程中允许的偏心(px)，超了先回中
        p('settle_time', 0.6)
        p('move_timeout', 15.0)
        g = self.get_parameter
        self.target_type = g('target_type').value
        self.board = (int(g('board_cols').value), int(g('board_rows').value),
                      float(g('square_size').value))
        self.aruco = (g('aruco_dict').value, int(g('aruco_id').value),
                      float(g('aruco_len').value))
        self.base_frame = g('base_frame').value
        self.tool_frame = g('tool_frame').value
        self.cam_optical = g('cam_optical_frame').value
        self.use_fallback_cam = bool(g('use_fallback_cam').value)
        self.cam_optical_fb = g('cam_optical_frame_fallback').value
        self._active_cam_frame = self.cam_optical
        self.tol_px = float(g('tol_px').value)
        self.max_iters = int(g('max_iters').value)
        self.gain = float(g('gain').value)
        self.target_distance = float(g('target_distance_m').value)
        self.dist_tol = float(g('dist_tol_m').value)
        self.speed = int(g('speed').value)
        self.settle = float(g('settle_time').value)
        self.move_timeout = float(g('move_timeout').value)
        self.max_step_m = float(g('max_step_m').value)
        self.min_step_m = float(g('min_step_m').value)
        self.img_stale_s = float(g('img_stale_s').value)
        self._motion_end_t = 0.0   # 最近一次运动结束时刻，用于拒绝旧帧
        self.ik_jump_limit = float(g('ik_jump_limit').value)
        self.goto_iters = int(g('goto_iters').value)
        self.goto_tilts = [float(x) for x in g('goto_tilts_deg').value]
        self.goto_rolls = [float(x) for x in g('goto_rolls_deg').value]
        self.goto_jump_limit = float(g('goto_jump_limit').value)
        self.goto_good_dq = float(g('goto_good_dq').value)
        self.goto_ik_timeout = float(g('goto_ik_timeout').value)
        self.ik_pick = str(g('ik_pick').value)
        self.ik_margin_min = float(g('ik_margin_min').value)
        self.ik_avoid_collisions = bool(g('ik_avoid_collisions').value)
        self.hard_joint_margin = np.deg2rad(float(g('hard_joint_margin_deg').value))
        self.ik_dq_pref = float(g('ik_dq_pref').value)
        self.tcp_pos_tol = float(g('tcp_pos_tol').value)
        self.tcp_rot_tol = float(g('tcp_rot_tol').value)
        self.last_quality = {}    # 最近一次到位质量，供落盘使用
        self._plan_calls = [0]    # 规划预算：整个 plan_best_pose 共享
        self._plan_t0 = 0.0
        self.plan_pref_dist = float(g('plan_pref_dist').value)
        self.plan_min_dist = float(g('plan_min_dist').value)
        self.plan_max_dist = float(g('plan_max_dist').value)
        self.plan_dist_steps = float(g('plan_dist_steps').value)
        self.plan_dist_n = int(g('plan_dist_n').value)
        self.plan_tilts = [float(x) for x in g('plan_tilts_deg').value]
        self.plan_az_step = float(g('plan_az_step').value)
        self.plan_rolls = [float(x) for x in g('plan_rolls_deg').value]
        self.plan_upright = bool(g('plan_upright').value)
        self.plan_joint_limit = float(g('plan_joint_limit').value)
        self.plan_margin_min = float(g('plan_margin_min').value)
        self.plan_aim_devs = [float(x) for x in g('plan_aim_devs_deg').value]
        self.plan_ik_timeout = float(g('plan_ik_timeout').value)
        self.plan_solver_timeout = float(g('plan_solver_timeout').value)
        self.plan_snapshot_file = str(g('plan_snapshot_file').value)
        self.plan_model_file = str(g('plan_model_file').value)
        self.plan_max_ik = int(g('plan_max_ik').value)
        self.plan_time_budget = float(g('plan_time_budget').value)
        self.plan_refine = bool(g('plan_refine').value)
        self.plan_execute = bool(g('plan_execute').value)
        self.plan_report_dir = str(g('plan_report_dir').value)
        self.capture_dir = str(g('capture_dir').value)
        self.track_rate = float(g('track_rate').value)
        self.track_deadband = float(g('track_deadband_px').value)
        self.track_lost_timeout = float(g('track_lost_timeout').value)
        self.track_max_step = float(g('track_max_step_m').value)
        self._track_stop = threading.Event()
        self._track_thread = None
        self._track_state = {'running': False, 'iters': 0, 'err_px': None,
                             'last_id': None, 'note': ''}
        self._motion_lock = threading.Lock()
        self._tcp_off = None
        self.joint_step_max = float(g('joint_step_max').value)
        self.jac_damping = float(g('jac_damping').value)
        self.jac_probe_delta = float(g('jac_probe_delta').value)
        self.jac_joints = [int(x) for x in g('jac_joints').value]
        self.joint_settle_tol = float(g('joint_settle_tol').value)
        self.use_moveit_ik = bool(g('use_moveit_ik').value)
        self.approach_step_m = float(g('approach_step_m').value)
        self.approach_iters = int(g('approach_iters').value)
        self.approach_joint_limit = float(g('approach_joint_limit').value)
        self.approach_search_step = float(g('approach_search_step').value)
        self.approach_rolls = [float(x) for x in g('approach_rolls_deg').value]
        self.approach_step = float(g('approach_step_rad').value)
        self.approach_joint = int(g('approach_joint').value)
        self.approach_max_steps = int(g('approach_max_steps').value)
        self.approach_center_tol = float(g('approach_center_tol_px').value)
        self._js = None
        self._js_t = 0.0
        self._jac = None
        self._movej_ok = None
        self._z_filt = None
        self._ik = None
        self._ik_link = 'Link6'
        self._ik_group = 'rm_group'
        self._ik_seed_pool = []
        self.desired_u = float(g('desired_u').value)
        self.desired_v = float(g('desired_v').value)

        self.bridge = None
        self.latest_img = None
        self.latest_img_t = 0.0
        self.K = None
        self.D = None
        self.fb_img = None          # 兜底(单色)流
        self.fb_img_t = 0.0
        self.K_fb = None
        self.D_fb = None
        self._active_src = 'color'  # 最近一次检测实际用的流
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self._move_event = None
        self._move_ok = None

        self.create_subscription(Image, g('camera_topic').value,
                                 self._on_image, 10, callback_group=self._io)
        self.create_subscription(CameraInfo, g('camera_info_topic').value,
                                 self._on_info, 10, callback_group=self._io)
        if self.use_fallback_cam:
            self.create_subscription(Image, g('camera_topic_fallback').value,
                                     self._on_image_fb, 10, callback_group=self._io)
            self.create_subscription(CameraInfo, g('camera_info_topic_fallback').value,
                                     self._on_info_fb, 10, callback_group=self._io)
        self.offset_pub = self.create_publisher(Movejp, MOVEJP_CMD, 10)
        self.movej_pub = self.create_publisher(Movej, MOVEJ_CMD, 10)
        self.create_subscription(JointState, '/joint_states', self._on_js, 20,
                                 callback_group=self._io)
        self.create_subscription(Bool, MOVEJ_RESULT, self._on_movej_result, 10,
                                 callback_group=self._io)
        self.create_subscription(Bool, MOVEJP_RESULT, self._on_move_result, 10,
                                 callback_group=self._io)
        self.tcp_pose = None
        self.create_subscription(Pose, TCP_POSE_TOPIC, self._on_tcp, 10,
                                 callback_group=self._io)
        for name, cb in [('measure', self.cb_measure),
                         ('align_to_target', self.cb_align),
                         ('selfcheck_tool_frame', self.cb_selfcheck),
                         ('track_start', self.cb_track_start),
                         ('track_stop', self.cb_track_stop),
                         ('track_status', self.cb_track_status),
                         ('approach_to_distance', self.cb_approach),
                         ('goto_centered', self.cb_goto_centered),
                         ('plan_best_pose', self.cb_plan_best_pose),
                         ('set_target', self.cb_set_target),
                         ('snap_measure', self.cb_capture)]:
            self.create_service(Trigger, f'/inspection/vision/{name}', cb,
                                callback_group=self._srv)
        # 运行时可切目标：ros2 param set /align_node aruco_id N
        try:
            self.add_on_set_parameters_callback(self._on_param_change)
        except Exception:  # noqa: BLE001
            pass
        self.get_logger().info(
            f'align_node 就绪: target={self.target_type} tol={self.tol_px}px '
            f'max_iters={self.max_iters} gain={self.gain} speed={self.speed} '
            f'max_step={self.max_step_m*1000:.0f}mm')

    # ---------- 回调 ----------
    def _on_image(self, msg):
        self.latest_img = msg
        self.latest_img_t = time.time()

    def _on_info(self, msg):
        self.K = np.array(msg.k, np.float64).reshape(3, 3)
        self.D = np.array(msg.d, np.float64)

    def _on_image_fb(self, msg):
        self.fb_img = msg
        self.fb_img_t = time.time()

    def _on_info_fb(self, msg):
        self.K_fb = np.array(msg.k, np.float64).reshape(3, 3)
        self.D_fb = np.array(msg.d, np.float64)

    def _on_move_result(self, msg):
        self._move_ok = msg.data
        if self._move_event is not None:
            self._move_event.set()

    def _on_tcp(self, msg):
        self.tcp_pose = msg

    # ---------- 工具 ----------
    def _lookup(self, target, source):
        return calib.matrix_from_transform(
            self.tf_buffer.lookup_transform(target, source, Time()))

    def _detect(self):
        """返回 (ok, message, info)"""
        # C1: 选流——彩色新鲜就用彩色，否则用单色兜底
        use_fb = False
        if self.latest_img is None:
            use_fb = True
        else:
            t_col = self.latest_img_t
            if t_col <= self._motion_end_t or (time.time() - t_col) > self.img_stale_s:
                use_fb = True
        if use_fb and self.use_fallback_cam and self.fb_img is not None \
                and self.fb_img_t > self._motion_end_t \
                and (time.time() - self.fb_img_t) <= self.img_stale_s:
            self._active_src = 'mono'
            self._active_cam_frame = self.cam_optical_fb
            latest, t_img, K, D = self.fb_img, self.fb_img_t, self.K_fb, self.D_fb
        else:
            self._active_src = 'color'
            self._active_cam_frame = self.cam_optical
            latest, t_img, K, D = (self.latest_img,
                                   getattr(self, 'latest_img_t', 0.0), self.K, self.D)
        if latest is None:
            return False, '尚无图像(彩色+单色都无)', None
        if K is None:
            return False, '尚无 camera_info(%s)' % self._active_src, None
        # 关键：低帧率下，运动结束后拿到的可能仍是运动前那一帧，用它算误差会
        # 朝错误方向继续推（实测会导致发散）。必须等一帧晚于运动结束时刻的图。
        if t_img <= getattr(self, '_motion_end_t', 0.0):
            return False, '图像陈旧(早于本次运动结束)', None
        stale = time.time() - t_img
        if stale > self.img_stale_s:
            # 拿旧帧硬算会让"误差不变"被误判成停滞，必须显式报陈旧
            return False, '图像陈旧(%.1fs)' % stale, None
        if self.bridge is None:
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
        img = self.bridge.imgmsg_to_cv2(latest, desired_encoding='bgr8')
        info = targets.detect(img, K, D, self.target_type, self.board, self.aruco)
        if info is None:
            return False, f'未检测到目标({self.target_type})', None
        h, w = img.shape[:2]
        cu = self.desired_u if self.desired_u >= 0 else float(self.K[0, 2])
        cv_ = self.desired_v if self.desired_v >= 0 else float(self.K[1, 2])
        info['error_px'] = np.array([info['uv'][0] - cu, info['uv'][1] - cv_])
        info['desired'] = (cu, cv_)
        info['frame'] = self._active_cam_frame
        info['src'] = self._active_src
        Z = float(info['p_cam'][2])            # 自适应 Z 滤波：真实位移直接重置
        if self._z_filt is None or abs(Z - self._z_filt) > 0.05:
            self._z_filt = Z
        else:
            self._z_filt = 0.7 * self._z_filt + 0.3 * Z
        return True, 'ok', info

    def _tcp_offset(self):
        """控制器TCP 与 TF Link6 的固定位置差（控制器 - TF），只测一次。"""
        if self._tcp_off is not None:
            return self._tcp_off
        t0 = time.time()
        while time.time() - t0 < 3.0:
            if self.tcp_pose is not None:
                try:
                    T = self._lookup(self.base_frame, self.tool_frame)
                except Exception:  # noqa: BLE001
                    time.sleep(0.1)
                    continue
                off = np.array([self.tcp_pose.position.x - T[0, 3],
                                self.tcp_pose.position.y - T[1, 3],
                                self.tcp_pose.position.z - T[2, 3]])
                if np.linalg.norm(off) < 0.1:
                    self._tcp_off = off
                    self.get_logger().info(
                        '控制器TCP 与 TF 的固定偏移: [%.1f %.1f %.1f]mm' % tuple(off * 1000))
                    return off
            time.sleep(0.1)
        self._tcp_off = np.zeros(3)
        self.get_logger().warn('未能测出 TCP 偏移，按 0 处理')
        return self._tcp_off

    def _apply_offset(self, d_tool):
        """互斥包装：align 与 track 不会同时下发运动指令。"""
        if not self._motion_lock.acquire(timeout=1.0):
            return False, '另一运动任务正在进行'
        try:
            return self._apply_offset_impl(d_tool)
        finally:
            self._motion_lock.release()

    # ---------------- 关节空间运动（本控制器 MoveJ_P 不动作，改用 MoveJ） ----------------
    def _on_js(self, msg):
        names = [f'joint{i}' for i in range(1, 7)]
        if len(msg.name) != len(msg.position) or not all(n in msg.name for n in names):
            return
        q = [float(msg.position[msg.name.index(n)]) for n in names]
        if not np.isfinite(q).all():
            return
        self._js = q
        self._js_t = time.time()

    def _on_movej_result(self, msg):
        self._movej_ok = msg.data

    def _joints(self, timeout=3.0):
        t0 = time.time()
        while time.time() - t0 < timeout and self._js is None:
            time.sleep(0.05)
        return list(self._js) if self._js is not None else None

    def _wait_joint_still(self, timeout=12.0):
        prev, stable = None, 0
        t_end = time.time() + timeout
        while time.time() < t_end:
            time.sleep(0.1)
            if self._js is None:
                continue
            cur = list(self._js)
            if prev is not None and max(abs(a - b) for a, b in zip(cur, prev)) < self.joint_settle_tol:
                stable += 1
            else:
                stable = 0
            prev = cur
            if stable >= 4:
                return True
        return False

    def _movej(self, joints, speed=None, target_T=None, strict=True, still_timeout=12.0):
        j_start = self._joints() or list(joints)
        m = Movej()
        m.joint = [float(x) for x in joints]
        m.speed = int(speed if speed else self.speed)
        m.dof = len(joints)
        m.trajectory_connect = 0
        m.block = False
        self._movej_ok = None
        self.movej_pub.publish(m)
        # 1) 先等"运动启动"（MoveJ 有启动延迟，否则会误判为已静止）
        t0 = time.time()
        while time.time() - t0 < 4.0:
            time.sleep(0.05)
            cur = self._js
            if cur is not None and max(abs(a - b) for a, b in zip(cur, j_start)) > self.joint_settle_tol:
                break
        # 2) 再等"静止"
        ok_still = self._wait_joint_still(timeout=still_timeout)
        self._motion_end_t = time.time()      # 之后只接受新于此刻的帧
        if not ok_still:
            return False
        # A5: 关节静止了不等于"位姿到位"——再验一次末端位姿（位置2mm / 姿态0.5°）
        if target_T is not None:
            pe = self._pose_error(target_T)
            if pe is not None:
                self.last_quality.update({'tcp_pos_err_m': pe[0], 'tcp_rot_err_rad': pe[1]})
                if not strict:
                    # 计划跳转：幅度大(Δq可达2rad)，控制器落点必然有偏差；
                    # 后续增量微调会收回来，因此只告警不判失败。
                    if pe[0] > self.tcp_pos_tol or pe[1] > self.tcp_rot_tol:
                        self.get_logger().warn(
                            '跳转落地偏差 位置%.1fmm 姿态%.2f° -> 交由后续微调修正'
                            % (pe[0] * 1000, np.degrees(pe[1])))
                else:
                    if pe[0] > 3.0 * self.tcp_pos_tol or pe[1] > 3.0 * self.tcp_rot_tol:
                        self.get_logger().warn(
                            '到位位姿严重超差: 位置 %.1fmm 姿态 %.2f° -> 判失败'
                            % (pe[0] * 1000, np.degrees(pe[1])))
                        return False
                    if pe[0] > self.tcp_pos_tol or pe[1] > self.tcp_rot_tol:
                        # 轻微超差：告警但放行（后续增量微调会收回来）
                        self.get_logger().warn(
                            '到位位姿轻微超差: 位置 %.1fmm 姿态 %.2f° -> 放行待微调'
                            % (pe[0] * 1000, np.degrees(pe[1])))
        return bool(self._movej_ok) if self._movej_ok is not None else True

    def _jacobian(self):
        """在线辨识"工具位置 vs 关节角"雅可比 (3xN)，一次探测后缓存。"""
        if self._jac is not None:
            return self._jac
        j0 = self._joints()
        if j0 is None:
            raise RuntimeError('拿不到 /joint_states')
        base = self._lookup(self.base_frame, self.tool_frame)[:3, 3].copy()
        cols = []
        for i in self.jac_joints:
            jp = list(j0)
            jp[i] += self.jac_probe_delta
            if not self._movej(jp):
                self.get_logger().warn(f'雅可比探测: 关节{i + 1} 运动未完成')
            p1 = self._lookup(self.base_frame, self.tool_frame)[:3, 3]
            cols.append((p1 - base) / self.jac_probe_delta)
            self._movej(j0)
        self._jac = np.array(cols).T
        self.get_logger().info('雅可比辨识完成: 3x%d, 列范数(mm/rad)=%s' % (
            self._jac.shape[1], np.round(np.linalg.norm(self._jac, axis=0) * 1000, 1).tolist()))
        return self._jac

    @staticmethod
    def _joint_margin(q):
        """关节限位余量：0=贴限位，1=在中位。返回最小的那个关节的余量。"""
        return min(1.0 - abs(float(q[i])) / JOINT_LIMITS[i] for i in range(6))

    def _pick_solution(self, sols):
        """从多个 IK 解里挑一个。

        A4 改进：不再只取"关节变化最小"（那会把腕关节冻住、把手臂推向限位/奇异），
        而是先淘汰限位余量过小的解，再优先挑余量最大的（同余量时取 Δq 小的）。
        """
        if not sols:
            return None
        cand = []
        for jj, dq in sols:
            if any(abs(float(jj[i])) > JOINT_LIMITS[i]-self.hard_joint_margin for i in range(6)):
                continue
            mg = self._joint_margin(jj)
            if mg < self.ik_margin_min:
                continue
            cand.append((mg, float(dq), jj))
        if not cand:
            return None
        if self.ik_pick == 'dq':
            mg, dq, jj = min(cand, key=lambda t: t[1])
        else:
            near = [c for c in cand if c[1] <= self.ik_dq_pref] or cand
            mg, dq, jj = max(near, key=lambda t: (round(t[0], 3), -t[1]))
        return jj, dq, mg

    def _pose_error(self, T_target):
        """当前 Link6 实际位姿 vs 目标位姿 -> (位置误差m, 姿态误差rad)。"""
        try:
            T_act = self._lookup(self.base_frame, self.tool_frame)
        except Exception:  # noqa: BLE001
            return None
        dp = float(np.linalg.norm(T_act[:3, 3] - np.asarray(T_target)[:3, 3]))
        dR = np.asarray(T_target)[:3, :3].T @ T_act[:3, :3]
        ang = float(np.arccos(np.clip((np.trace(dR) - 1.0) / 2.0, -1.0, 1.0)))
        return dp, ang

    def _ik_client(self):
        """获取 IK 客户端。服务不可用时"快速失败"：
        否则跳转法一轮要枚举上百个候选，每个都空等超时 → 一轮就是十几分钟空转。
        """
        if self._ik is None:
            now = time.time()
            if now < getattr(self, '_ik_retry_after', 0.0):
                return None                      # 冷却期内直接返回，不再等待
            self._ik = self.create_client(GetPositionIK, '/compute_ik')
            if not self._ik.wait_for_service(timeout_sec=3.0):
                self._ik = None
                self._ik_retry_after = now + 10.0   # 10 秒内不再重试
                self.get_logger().error('/compute_ik 不可用(MoveIt 是否已退出?)')
        return self._ik

    def _ik_solve_all(self, pose, seeds, timeout=6.0):
        """求解 IK，返回 [(joints, max|dq|), ...] 全部成功解。"""
        cli = self._ik_client()
        if cli is None:
            return []
        cur = self._joints()
        out = []
        for sd in seeds:
            if sd is None:
                continue
            req = GetPositionIK.Request()
            req.ik_request = PositionIKRequest()
            req.ik_request.group_name = self._ik_group
            req.ik_request.ik_link_name = self._ik_link
            ps = PoseStamped()
            ps.header.frame_id = self.base_frame
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose = pose
            req.ik_request.pose_stamped = ps
            rs = RobotState()
            js = JointState()
            js.name = [f'joint{i}' for i in range(1, 7)]
            js.position = [float(x) for x in list(sd)[:6]]
            rs.joint_state = js
            req.ik_request.robot_state = rs
            req.ik_request.avoid_collisions = self.ik_avoid_collisions
            req.ik_request.timeout.sec = int(self.plan_solver_timeout)
            req.ik_request.timeout.nanosec = int((self.plan_solver_timeout%1)*1e9)
            fut = cli.call_async(req)
            ev = _threading.Event()
            fut.add_done_callback(lambda f: ev.set())
            if not ev.wait(timeout=timeout):
                continue
            try:
                res = fut.result()
            except Exception:  # noqa: BLE001
                continue
            if res.error_code.val != 1:
                continue
            names = list(res.solution.joint_state.name)
            if not all(f'joint{i}' in names for i in range(1, 7)):
                continue
            jj = [res.solution.joint_state.position[names.index(f'joint{i}')]
                  for i in range(1, 7)]
            if cur is not None:
                dq = max(abs(a - b) for a, b in zip(jj, cur))
            else:
                dq = 0.0
            out.append((jj, float(dq)))
        return out

    def _ik_solve_only(self, pose, seeds, timeout=6.0):
        """多初始解求解 IK，返回 (ok, joints, msg)。"""
        cli = self._ik_client()
        if cli is None:
            return False, None, 'compute_ik 不可用'
        last = '?'
        for sd in seeds:
            if sd is None:
                continue
            req = GetPositionIK.Request()
            req.ik_request = PositionIKRequest()
            req.ik_request.group_name = self._ik_group
            req.ik_request.ik_link_name = self._ik_link
            ps = PoseStamped()
            ps.header.frame_id = self.base_frame
            ps.header.stamp = self.get_clock().now().to_msg()
            ps.pose = pose
            req.ik_request.pose_stamped = ps
            rs = RobotState()
            js = JointState()
            js.name = [f'joint{i}' for i in range(1, 7)]
            js.position = [float(x) for x in list(sd)[:6]]
            rs.joint_state = js
            req.ik_request.robot_state = rs
            req.ik_request.avoid_collisions = self.ik_avoid_collisions
            fut = cli.call_async(req)
            ev = _threading.Event()
            fut.add_done_callback(lambda f: ev.set())
            if not ev.wait(timeout=timeout):
                last = '超时'
                continue
            try:
                res = fut.result()
            except Exception as e:  # noqa: BLE001
                last = f'异常 {e}'
                continue
            last = res.error_code.val
            if res.error_code.val != 1:
                continue
            names = list(res.solution.joint_state.name)
            if not all(f'joint{i}' in names for i in range(1, 7)):
                continue
            jj = [res.solution.joint_state.position[names.index(f'joint{i}')]
                  for i in range(1, 7)]
            return True, jj, 'ok'
        return False, None, f'IK 失败(末次 {last})'

    @staticmethod
    def _rot_between(a, b):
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

    @staticmethod
    def _pose_from_T(T):
        p = Pose()
        p.position.x, p.position.y, p.position.z = (float(T[0, 3]), float(T[1, 3]),
                                                   float(T[2, 3]))
        x, y, z, w = calib.matrix_to_quaternion(T[:3, :3])
        p.orientation.x, p.orientation.y = x, y
        p.orientation.z, p.orientation.w = z, w
        return p

    def _ik_move(self, target_pose, seed_joints):
        """用 MoveIt /compute_ik 求解目标位姿，再用 MoveJ 执行。"""
        ok, jj, msg = self._ik_solve_only(target_pose, [seed_joints])
        if not ok:
            return False, msg, None
        if not self._movej(jj):
            return False, 'IK解执行未完成', jj
        self._ik_seed_pool.insert(0, jj)
        del self._ik_seed_pool[6:]
        return True, 'IK+MoveJ ' + np.array2string(np.array(jj), precision=3), jj

    def _ik_apply_dtool(self, d_tool):
        """用 IK 实现"工具系平移 d_tool"。

        关键：KDL 是局部解算器，只给"当前关节"一个初值经常返回 -31(无解)，
        于是退化成慢速关节步进、几乎推不动目标（实测 y 方向卡在 120px 推不动）。
        改为多初值枚举，取关节变化最小的可行解。
        """
        try:
            T = self._lookup(self.base_frame, self.tool_frame)
        except Exception as e:  # noqa: BLE001
            return False, f'TF 不可用: {e}'
        d_base = T[:3, :3] @ np.asarray(d_tool, np.float64)
        pose = Pose()
        pose.position.x = float(T[0, 3] + d_base[0])
        pose.position.y = float(T[1, 3] + d_base[1])
        pose.position.z = float(T[2, 3] + d_base[2])
        x, y, z, w = calib.matrix_to_quaternion(T[:3, :3])
        pose.orientation.x, pose.orientation.y = x, y
        pose.orientation.z, pose.orientation.w = z, w
        cur = self._joints() or [0.0] * 6
        seeds = [cur] + list(self._ik_seed_pool) + [[0.0] * 6]
        sols = self._ik_solve_all(pose, seeds)
        pick = self._pick_solution(sols)
        if pick is None:
            return False, 'IK 无可行解(限位余量均不足或全失败)'
        jj, dq, mg = pick
        if dq > self.ik_jump_limit:
            return False, 'IK 解需 Δq=%.2frad 超上限' % dq
        if not self._movej(jj, target_T=T):
            return False, 'IK 解执行未完成或末端位姿超差'
        self._ik_seed_pool.insert(0, jj)
        del self._ik_seed_pool[6:]
        self.last_quality.update({'dq': dq, 'margin': mg, 'joints': list(jj)})
        return True, 'IK跳转 Δq=%.2f 余量%.0f%% %s' % (
            dq, mg * 100, np.array2string(np.array(jj), precision=3))

    def _apply_offset_impl(self, d_tool):
        """优先用 MoveIt IK 做工具系平移；失败再退回关节空间步进。"""
        if self.use_moveit_ik:
            ok, msg = self._ik_apply_dtool(d_tool)
            if ok:
                return True, msg
            self.get_logger().warn(f'IK 方式失败({msg})，回退关节空间步进')
        try:
            J = self._jacobian()
        except Exception as e:  # noqa: BLE001
            return False, f'雅可比辨识失败: {e}'
        # J 是"关节->基座位移"，而 d_tool 在工具系：先旋转到基座系
        try:
            R = self._lookup(self.base_frame, self.tool_frame)[:3, :3]
        except Exception as e:  # noqa: BLE001
            return False, f'TF 不可用: {e}'
        d_base = R @ np.asarray(d_tool, np.float64)
        A = J @ J.T + (self.jac_damping ** 2) * np.eye(3)
        dq = np.asarray(J.T @ np.linalg.solve(A, d_base), np.float64).reshape(-1)
        dq = np.clip(dq, -self.joint_step_max, self.joint_step_max)
        if float(np.max(np.abs(dq))) < 1e-4:
            return False, '关节步长过小'
        j0 = self._joints()
        if j0 is None:
            return False, '拿不到 /joint_states'
        jt = [j0[k] + (dq[k] if k < len(dq) else 0.0) for k in range(len(j0))]
        ok = self._movej(jt)
        return ok, ('关节步进 ' + np.array2string(dq, precision=4)) if ok else '关节运动未完成'

    def _tool_offset_cmd(self, info):
        du, dv = info['error_px']
        Z = float(info['p_cam'][2])
        # Z 低通滤波：只在噪声级别(≤5cm)做平滑；真实位移直接重置，
        # 否则换位姿后残留值会让距离判断严重滞后（曾造成 0.58 vs 0.79 的假读数）
        if self._z_filt is None or abs(Z - self._z_filt) > 0.05:
            self._z_filt = Z
        else:
            self._z_filt = 0.7 * self._z_filt + 0.3 * Z
        Z = self._z_filt
        T_tool_cam = self._lookup(self.tool_frame, self._active_cam_frame)
        d_tool, d_cam = targets.tool_offset_from_pixel_error(
            du, dv, Z, self.K, T_tool_cam[:3, :3], self.gain)
        if self.target_distance > 0.0:
            # 相机光轴 +z 为前方：需要靠近时前进 (Z - 目标)
            dz = (Z - self.target_distance) * self.gain
            d_cam = d_cam + np.array([0.0, 0.0, dz])
            d_tool = T_tool_cam[:3, :3] @ d_cam
        n = float(np.linalg.norm(d_tool))
        if n > self.max_step_m:                      # 单步限幅，避免 MoveL 规划失败
            d_tool = d_tool * (self.max_step_m / n)
        return d_tool, d_cam, Z

    # ---------- 服务 ----------
    def cb_measure(self, req, resp):
        ok, msg, info = self._detect()
        if not ok:
            resp.success = False
            resp.message = msg
            return resp
        d_tool, d_cam, Z = self._tool_offset_cmd(info)
        Z_raw = float(info['p_cam'][2])
        resp.success = True
        extra = f"ID {info['id']} " if info.get('id') is not None else ''
        resp.message = ('[源:%s] 目标(%s%s) 像素(%.1f,%.1f) 期望(%.1f,%.1f) 偏差(%.1f,%.1f)px, '
                        '深度 %.3fm(原始 %.3fm), 所需工具系平移 [%.1f %.1f %.1f]mm' % (
                            info.get('src', '?'), self.target_type, extra,
                            info['uv'][0], info['uv'][1],
                            info['desired'][0], info['desired'][1],
                            info['error_px'][0], info['error_px'][1], Z, Z_raw,
                            d_tool[0] * 1000, d_tool[1] * 1000, d_tool[2] * 1000))
        return resp

    def cb_align(self, req, resp):
        log = []
        prev_err = None
        stall = 0
        for it in range(1, self.max_iters + 1):
            stall_img = 0
            while True:
                ok, msg, info = self._detect()
                if ok or '图像陈旧' not in msg:
                    break
                stall_img += 1
                if stall_img > 20:
                    resp.success = False
                    resp.message = f'第{it}次: 相机持续无新帧({msg})'
                    return resp
                time.sleep(0.5)
            if not ok:
                resp.success = False
                resp.message = f'第{it}次: {msg}'
                return resp
            du, dv = info['error_px']
            err = float(np.hypot(du, dv))
            d_tool, d_cam, Z = self._tool_offset_cmd(info)
            dz_err = abs(Z - self.target_distance) if self.target_distance > 0 else 0.0
            log.append(f'#{it}[{info.get("src","?")}] 偏差({du:.1f},{dv:.1f})px |{err:.1f}px| Z={Z:.3f}m '
                       f'dZ={dz_err*100:.1f}cm '
                       f'Δtool=({d_tool[0]*1000:.1f},{d_tool[1]*1000:.1f},'
                       f'{d_tool[2]*1000:.1f})mm')
            self.get_logger().info(log[-1])
            dist_ok = (self.target_distance <= 0) or (dz_err <= self.dist_tol)
            if err <= self.tol_px and dist_ok:
                resp.success = True
                resp.message = ('已对准(≤%.1fpx%s): 迭代 %d 次, 最终偏差 %.2fpx (≈%.2fmm), '
                                'Z=%.3fm; ' % (self.tol_px,
                                               '' if self.target_distance <= 0 else
                                               ', 距离±%.0fcm' % (self.dist_tol * 100),
                                               it - 1, err,
                                               err / self.K[0, 0] * Z * 1000, Z)
                                + ' / '.join(log))
                return resp
            step = float(np.linalg.norm(d_tool))
            if step < self.min_step_m:
                resp.success = err <= max(2.0 * self.tol_px, 2.0)
                resp.message = ('收敛到步长下限: 最终偏差 %.2fpx (step %.2fmm); '
                                % (err, step * 1000) + ' / '.join(log))
                return resp
            # 停滞判定：连续 3 次没有实质改善才算停滞；且误差已接近判定线时
            # 直接算成功（实测会在 1.5~1.9px 处轻微震荡，不能判失败）
            if prev_err is not None and (prev_err - err) < 0.3:
                stall += 1
                if stall >= 3:
                    ok_px = max(2.0 * self.tol_px, 2.0)
                    resp.success = err <= ok_px
                    resp.message = (('已对准(%.1fpx内): 最终偏差 %.2fpx' % (ok_px, err))
                                    if resp.success else
                                    ('停滞且偏差过大: %.2fpx' % err)) + ' / '.join(log)
                    return resp
            else:
                stall = 0
            prev_err = err
            ok2, m2 = self._apply_offset(d_tool)
            if not ok2:
                resp.success = False
                resp.message = f'第{it}次运动失败: {m2}; ' + ' / '.join(log)
                return resp
            time.sleep(self.settle)
        ok, msg, info = self._detect()
        err = float(np.hypot(*info['error_px'])) if ok else -1.0
        resp.success = err >= 0 and err <= self.tol_px
        resp.message = ('达到最大迭代 %d, 最终偏差 %.1fpx' % (self.max_iters, err)
                        + ' / '.join(log))
        return resp

    # ---------------- 逼近到指定距离（关节空间自适应） ----------------
    def _detect_z(self):
        ok, msg, info = self._detect()
        if not ok:
            return None, None, msg
        Z = float(info['p_cam'][2])
        if self._z_filt is None or abs(Z - self._z_filt) > 0.05:
            self._z_filt = Z
        else:
            self._z_filt = 0.6 * self._z_filt + 0.4 * Z
        return info['error_px'], self._z_filt, 'ok'

    def _center_once(self, info_like_error):
        """用一次关节步进把偏差压小。"""
        du, dv = info_like_error
        Z = self._z_filt if self._z_filt else 0.5
        try:
            R_tc = self._lookup(self.tool_frame, self._active_cam_frame)[:3, :3]
        except Exception as e:  # noqa: BLE001
            return False, f'TF 不可用: {e}'
        d_tool, _ = targets.tool_offset_from_pixel_error(du, dv, Z, self.K, R_tc, self.gain)
        n = float(np.linalg.norm(d_tool))
        if n > self.max_step_m:
            d_tool = d_tool * (self.max_step_m / n)
        return self._apply_offset(d_tool)

    def _on_param_change(self, params):
        """运行时切目标 / 改偏好距离（免去每个目标重启节点）。"""
        from rcl_interfaces.msg import SetParametersResult
        for prm in params:
            if prm.name == 'aruco_id':
                self.aruco = (self.aruco[0], int(prm.value), self.aruco[2])
            elif prm.name == 'aruco_len':
                self.aruco = (self.aruco[0], self.aruco[1], float(prm.value))
            elif prm.name == 'target_distance_m':
                self.target_distance = float(prm.value)
            elif prm.name == 'plan_pref_dist':
                self.plan_pref_dist = float(prm.value)
            elif prm.name == 'plan_min_dist':
                self.plan_min_dist = float(prm.value)
            elif prm.name == 'plan_max_dist':
                self.plan_max_dist = float(prm.value)
            elif prm.name == 'target_type':
                self.target_type = str(prm.value)
            elif prm.name == 'plan_execute':
                self.plan_execute = bool(prm.value)
            elif prm.name == 'plan_report_dir':
                self.plan_report_dir = str(prm.value)
            elif prm.name == 'plan_snapshot_file':
                self.plan_snapshot_file = str(prm.value)
            elif prm.name == 'plan_model_file':
                self.plan_model_file = str(prm.value)
        self.get_logger().info('参数更新 -> 目标ID=%s 偏好距离=%.3f'
                               % (self.aruco[1], self.plan_pref_dist))
        return SetParametersResult(successful=True)

    def cb_set_target(self, req, resp):
        """报告/确认当前目标（真正的切换走 param set）。"""
        resp.success = True
        resp.message = '当前目标ID=%s 距离偏好=%.3fm 类型=%s' % (
            self.aruco[1], self.plan_pref_dist, self.target_type)
        return resp

    def _current_frame(self):
        """取当前可用于拍照的一帧 -> (bgr图, K, D, frame名, 来源) 或 None"""
        use_fb = False
        if self.latest_img is None:
            use_fb = True
        elif (self.latest_img_t <= self._motion_end_t
              or (time.time() - self.latest_img_t) > self.img_stale_s):
            use_fb = True
        if use_fb and self.use_fallback_cam and self.fb_img is not None \
                and self.fb_img_t > self._motion_end_t \
                and (time.time() - self.fb_img_t) <= self.img_stale_s:
            msg, K, D, fr, src = self.fb_img, self.K_fb, self.D_fb, self.cam_optical_fb, 'mono'
        else:
            msg, K, D, fr, src = (self.latest_img, self.K, self.D,
                                  self.cam_optical, 'color')
        if msg is None or K is None:
            return None
        if self.bridge is None:
            from cv_bridge import CvBridge
            self.bridge = CvBridge()
        try:
            img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:  # noqa: BLE001
            return None
        return img, K, D, fr, src

    def cb_capture(self, req, resp):
        """拍照 + 测量合并：存原图与标注图，并返回该目标的实测像素偏差。"""
        import os as _os
        import time as _t
        import cv2 as _cv2
        cur = self._current_frame()
        if cur is None:
            # 等一帧新的
            for _ in range(20):
                _t.sleep(0.5)
                cur = self._current_frame()
                if cur is not None:
                    break
        if cur is None:
            resp.success = False
            resp.message = '拍照失败: 无可用图像'
            return resp
        img, K, D, _fr, src = cur
        try:
            _os.makedirs(self.capture_dir, exist_ok=True)
            ts = _t.strftime('%H%M%S')
            base = 'ID%s_%s' % (self.aruco[1], ts)
            raw = _os.path.join(self.capture_dir, base + '.jpg')
            _cv2.imwrite(raw, img)
            # 标注 + 实测偏差
            info = targets.detect(img, K, D, self.target_type, self.board, self.aruco)
            vis = img.copy()
            cx, cy = float(K[0, 2]), float(K[1, 2])
            _cv2.drawMarker(vis, (int(round(cx)), int(round(cy))), (0, 255, 0),
                            _cv2.MARKER_CROSS, 24, 2)
            line = ''
            if info is not None:
                # 注意: targets.detect() 不返回 error_px（那是 _detect() 补的），这里自己算
                cu = self.desired_u if self.desired_u >= 0 else float(K[0, 2])
                cv_ = self.desired_v if self.desired_v >= 0 else float(K[1, 2])
                du = float(info['uv'][0] - cu)
                dv = float(info['uv'][1] - cv_)
                err = float((du * du + dv * dv) ** 0.5)
                try:
                    _cv2.drawMarker(vis, (int(info['uv'][0]), int(info['uv'][1])),
                                    (0, 0, 255), _cv2.MARKER_CROSS, 18, 2)
                    _cv2.putText(vis, 'ID%s err=(%.1f,%.1f)px Z=%.3fm' %
                                 (info.get('id'), du, dv, info['p_cam'][2]),
                                 (max(0, int(info['uv'][0]) - 140),
                                  min(vis.shape[0] - 8, int(info['uv'][1]) + 34)),
                                 _cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
                except Exception:  # noqa: BLE001
                    pass
                line = '偏差(%.1f,%.1f)px 合成%.2fpx Z=%.3fm' % (du, dv, err, info['p_cam'][2])
            ann = _os.path.join(self.capture_dir, base + '_annotated.jpg')
            _cv2.imwrite(ann, vis)
            resp.success = True
            resp.message = ('已保存 %s [源:%s] %s' % (raw, src, line)).strip()
        except Exception as e:  # noqa: BLE001
            resp.success = False
            resp.message = '拍照异常: %s' % e
        return resp

    # ================= plan_best_pose：统一最优位姿求解 =================
    def _cam_pose_for(self, M, D, tilt, az, aim_dev, roll, m_up, n_dir, a1, a2, R_cur):
        """按"距离D/倾斜tilt/方位az/光轴偏离aim_dev/滚转roll"构造相机位姿(基座系4x4)。"""
        return camera_pose(M, D, tilt, az, aim_dev, roll, m_up, n_dir, a1, a2)

    def _plan_view_solution(self, camera, T_lc, seeds, dq_lim, mg_min):
        flange = camera @ np.linalg.inv(T_lc)
        if self._reach_bounds is not None and self._reach_bounds.excluded(flange):
            self._plan_excluded += 1
            return None
        key = tuple(np.round(flange, 10).flat)
        if key not in self._plan_cache:
            self._plan_calls[0] += 1
            self._plan_cache[key] = self._ik_solve_all(self._pose_from_T(flange), seeds, timeout=self.plan_ik_timeout)
        pick = self._pick_solution(self._plan_cache[key])
        return (*pick, flange, None, camera) if pick is not None else None

    def _plan_search(self, M, n_dir, a1, a2, m_up, T_lc, d_now, D_pref,
                     aim_devs, dq_lim, mg_min, seeds):
        """按字典序搜索。返回 (score, 记录dict) 或 None。

        搜索档顺序为 aim 偏差 -> 距离(偏好、先近后远) -> 倾斜。
        每档内对方位/滚转的可行解按 (居中残差px, |D-D偏好|, tilt,
        滚转偏离, -限位余量, dq) 排序。命中一档即返回。
        """
        best = None
        fx = float(self.K[0, 0]) if self.K is not None else 644.0
        calls = self._plan_calls      # 跨多次 _plan_search 共享（整次规划一份预算）
        t0 = self._plan_t0

        def budget_ok():
            if calls[0] >= self.plan_max_ik:
                return False
            if time.time() - t0 > self.plan_time_budget:
                return False
            return True

        for aim in aim_devs:
            res_px = abs(aim) * np.pi / 180.0 * fx
            # 距离优先：先在偏好距离上把所有倾斜试一遍；该距离完全无解才换距离。
            # 距离阶梯"先近后远"（用户偏好更近）。
            for di in range(0, self.plan_dist_n + 1):
                for sgn in ([1] if di == 0 else [-1, 1]):
                    D = D_pref + sgn * di * self.plan_dist_steps
                    if not budget_ok():
                        break
                    for tilt in self.plan_tilts:
                        if D > self.plan_max_dist+1e-9 or not meets_view_standoff(D, tilt, self.plan_min_dist):
                            continue
                        found = None
                        if not budget_ok():
                            break
                        for az in ([0] if tilt == 0 else range(0, 360, int(self.plan_az_step))):
                            if not budget_ok():
                                break
                            for roll in (CAMERA_ROLL_DEG if self._camera_roll_discrete else self.plan_rolls):
                                if not budget_ok():
                                    break
                                T = self._cam_pose_for(M, D, tilt, az, aim, 0.0 if self._camera_roll_discrete else roll,
                                                       m_up, n_dir, a1, a2, None)
                                if self._camera_roll_discrete:
                                    T = rolled_camera_pose(T, roll)
                                pick = self._plan_view_solution(T, T_lc, seeds, dq_lim, mg_min)
                                if pick is None:
                                    continue
                                jj, dq, mg, target_link6, solved_roll, actual_camera = pick
                                if dq > dq_lim or mg < mg_min:
                                    continue
                                measured_roll = roll if solved_roll is None else solved_roll
                                sc = (res_px, abs(D - D_pref), tilt,
                                      abs(measured_roll), -mg, dq)
                                if found is None or sc < found[0]:
                                    found = (sc, {'D': D, 'tilt': tilt, 'az': az,
                                                  'roll': measured_roll, 'aim_dev': aim,
                                                  'jj': list(jj), 'dq': dq, 'margin': mg,
                                                  'res_px': res_px,
                                                  'target_Link6_matrix': target_link6.tolist(),
                                                  'camera_base': actual_camera.tolist()})
                            if found is not None and found[0][0] <= 0.0 and tilt == 0.0 \
                                    and di == 0 and abs(aim) < 1e-9:
                                break        # 完美解(居中+正对+偏好距离)，可提前结束
                        if found is not None:
                            self.get_logger().info(
                                '规划: 命中档 D=%.3f tilt=%.0f aim=%.1f (IK调用%d次, %.1fs)'
                                % (D, tilt, aim, calls[0], time.time() - t0))
                            return found     # 本档已找到：按顺序即最优档
                        if not budget_ok():
                            break
            if best is not None:
                return best
        self.get_logger().warn('规划搜索用尽预算: IK调用%d次, %.1fs'
                               % (calls[0], time.time() - t0))
        return best

    def cb_plan_best_pose(self, req, resp):
        """阶段2核心：统一"最优位姿"求解。

        降级分阶段执行：先 aim=0 且使用原限位余量/Δq 门槛；无解后放宽
        余量/Δq 门槛；仍无解才允许光轴偏离。每个阶段内依次按 aim 偏差、
        距离(偏好距离后先近后远)、倾斜查找，第一档有解即返回；档内再按
        距离偏好、倾斜、滚转、限位余量和 Δq 排序。
        """
        self._plan_calls = [0]            # 重置预算：整次规划上限 = plan_max_ik / plan_time_budget
        self._plan_cache = {}
        self._plan_excluded = 0
        self._reach_bounds = None
        self._discrete_wrist = None
        discrete = bool(self.get_parameter('plan_discrete_camera_roll').value or
                        self.get_parameter('plan_discrete_wrist').value)
        self._camera_roll_discrete = discrete
        try:
            if self.plan_model_file:
                from pathlib import Path
                from inspection_pkg.kinematic_bounds import ReachBounds
                model = Path(self.plan_model_file).read_text()
                self._reach_bounds = ReachBounds(model)
        except (OSError, ValueError) as exc:
            resp.success = False
            resp.message = f'规划模型不可用: {exc}'
            return resp
        self._plan_t0 = time.time()
        self._wrist_deadline = time.monotonic() + self.plan_time_budget
        log = []
        if self.plan_snapshot_file:
            # A current-session Home image snapshot keeps targets available
            # after the camera has moved. It is never a previous-run fallback.
            import json
            from pathlib import Path
            try:
                if self.plan_execute: raise ValueError('snapshot selection requires plan_execute=false')
                snapshot=json.loads(Path(self.plan_snapshot_file).read_text())
                item=snapshot['targets'][str(self.aruco[1])]
                info=dict(item);info['T_cam_target']=np.array(item['T_cam_target'])
                self._active_cam_frame=snapshot['frame'];self._active_src='session_home_rgb'
                T_bc=np.array(snapshot['T_base_camera']);T_lc=np.array(snapshot['T_Link6_camera'])
            except Exception as exc:
                resp.success=False;resp.message=f'本轮Home目标快照不可用: {exc}';return resp
        else:
            return self._plan_best_live(req,resp)
        return self._plan_best_geometry(info,T_bc,T_lc,resp,log)

    def _plan_best_live(self,req,resp):
        log=[]
        it, ok = 0, False
        while it < 3:
            ok = False
            for _ in range(20):
                ok, msg, info = self._detect()
                if ok or '图像陈旧' not in msg:
                    break
                time.sleep(0.5)
            it += 1
            if ok:
                break
        if not ok:
            resp.success = False
            resp.message = '规划失败: %s' % msg
            return resp

        try:
            T_bc = self._lookup(self.base_frame, self._active_cam_frame)
            T_lc = self._lookup(self.tool_frame, self._active_cam_frame)
        except Exception as e:  # noqa: BLE001
            resp.success = False
            resp.message = 'TF 不可用: %s' % e
            return resp

        return self._plan_best_geometry(info,T_bc,T_lc,resp,log)

    def _plan_best_geometry(self,info,T_bc,T_lc,resp,log):
        cam = T_bc[:3, 3].copy()
        R_bc = T_bc[:3, :3].copy()
        M = cam + R_bc @ np.asarray(info['p_cam'], np.float64)   # 码心(基座系)
        d_now = float(np.linalg.norm(cam - M))
        R_ct = info['T_cam_target'][:3, :3]
        n_dir, m_up, a1, a2 = marker_axes(M, cam, R_bc @ R_ct)
        D_pref = min(self.plan_max_dist, max(self.plan_min_dist,
                     self.plan_pref_dist if self.plan_pref_dist > 0 else d_now))
        # 规划用较少初值(2个)以扩大候选覆盖
        seeds = [self._joints() or [0.0] * 6, [0.0] * 6]

        self.get_logger().info('plan: 检测完成 码心=%s 距基座%.3fm 当前距离%.3fm 偏好%.3fm'
                               % (np.round(M, 3), float(np.linalg.norm(M)), d_now, D_pref))
        # ① 理想档：光轴严格指向码心
        self.get_logger().info('plan: ① 理想档(光轴指向码心) 开始')
        hit = self._plan_search(M, n_dir, a1, a2, m_up, T_lc, d_now, D_pref,
                                [0.0], self.plan_joint_limit, self.plan_margin_min, seeds)
        degraded, reason = False, ''
        if hit is None:
            self.get_logger().info('plan: ① 无解 -> ② 放宽安全余量')
            # ② 放宽安全余量
            hit = self._plan_search(M, n_dir, a1, a2, m_up, T_lc, d_now, D_pref,
                                    [0.0], self.plan_joint_limit * 1.3,
                                    max(0.02, self.plan_margin_min * 0.5), seeds)
            if hit is not None:
                degraded, reason = True, '需放宽限位余量/关节变化'
        if hit is None:
            self.get_logger().info('plan: ② 无解 -> ③ 降级(允许光轴偏离)')
            # ③ 降级：允许光轴偏离码心（照片里码会偏心）
            hit = self._plan_search(M, n_dir, a1, a2, m_up, T_lc, d_now, D_pref,
                                    self.plan_aim_devs, self.plan_joint_limit * 1.5, 0.02, seeds)
            if hit is not None:
                degraded, reason = True, '该码位置受限：只能偏视(预计偏心 %.0fpx)' % hit[0][0]

        if hit is None:
            rec = {'id': info.get('id'), 'ok': False, 'degraded': True,
                   'reason': 'unknown_no_solution_within_candidate_and_IK_budget',
                   'marker': [round(float(x), 4) for x in M],
                   'dist_now': round(d_now, 4), 'frame': self._active_cam_frame,
                   'src': info.get('src')}
            self._write_plan_report(rec)
            resp.success = False
            resp.message = ('本次预算未解出: 码心 %s 距基座 %.3fm; 不代表不可达; 报告已落盘'
                            % (np.round(M, 3), np.linalg.norm(M)))
            return resp

        score, r = hit
        # A6 局部精修：在最优解邻域用半步长再搜一遍
        local_opt = True
        if self.plan_refine and r['aim_dev'] == 0.0 and not degraded:
            best2 = hit
            for dt in (-5.0, 5.0):
                if self._plan_calls[0] >= self.plan_max_ik or time.monotonic() >= self._wrist_deadline:
                    break
                tilt = max(0.0, r['tilt'] + dt)
                roll = r['roll']
                T = self._cam_pose_for(M, r['D'], tilt, r['az'], 0.0, roll, m_up, n_dir, a1, a2, None)
                pick = self._plan_view_solution(T, T_lc, seeds, self.plan_joint_limit, self.plan_margin_min)
                if pick is None:
                    continue
                jj, dq, mg, target_link6, solved_roll, actual_camera = pick
                if dq > self.plan_joint_limit or mg < self.plan_margin_min:
                    continue
                roll = roll if solved_roll is None else solved_roll
                sc = (0.0, abs(r['D'] - D_pref), tilt, abs(roll), -mg, dq)
                if sc < best2[0]:
                    best2 = (sc, {'D': r['D'], 'tilt': tilt, 'az': r['az'],
                                  'roll': roll, 'aim_dev': 0.0, 'jj': list(jj),
                                  'dq': dq, 'margin': mg, 'res_px': 0.0,
                                  'target_Link6_matrix': target_link6.tolist(),
                                  'camera_base': actual_camera.tolist()})
                    local_opt = False
            hit = best2
            score, r = hit

        rec = {'id': info.get('id'), 'ok': True, 'degraded': degraded, 'reason': reason,
               'dist_now': round(d_now, 4), 'D': round(r['D'], 4),
               'D_pref': round(D_pref, 4), 'tilt_deg': round(r['tilt'], 1),
               'az_deg': round(r['az'], 1), 'roll_deg': round(r['roll'], 1),
               'aim_dev_deg': round(r['aim_dev'], 1), 'expect_px': round(r['res_px'], 1),
               'dq': round(r['dq'], 4), 'margin': round(r['margin'], 4),
               'joints': [round(float(x), 5) for x in r['jj']],
               'camera_roll_deg': round(float(r['roll']), 1),
               'camera_roll_mode': 'optical_axis_local' if self._camera_roll_discrete else 'continuous',
               'local_optimum': local_opt, 'frame': self._active_cam_frame,
               'src': info.get('src'), 'marker': [round(float(x), 4) for x in M],
               'view_axis': 'observed_marker_normal_facing_camera',
               'normal_base': n_dir.tolist(), 'candidate_evaluations': self._plan_calls[0],
               'algebraically_excluded_candidates': self._plan_excluded,
               'target_Link6_matrix': r['target_Link6_matrix'], 'camera_base': r['camera_base']}
        self._write_plan_report(rec)

        if not self.plan_execute:
            resp.success = True
            resp.message = ('[仅规划] D=%.3fm tilt=%.0f° az=%.0f° roll=%.0f° Δq=%.2f 余量%.0f%%'
                            % (r['D'], r['tilt'], r['az'], r['roll'], r['dq'], r['margin'] * 100))
            return resp

        T_bl = np.array(r['target_Link6_matrix'])
        # 计划跳转幅度大(Δq可达2rad)，等稳时间放宽到 60s，否则会误报"执行未完成"
        if not self._movej(r['jj'], target_T=T_bl, strict=False, still_timeout=60.0):
            resp.success = False
            resp.message = '最优位姿执行未完成; ' + ' / '.join(log)
            return resp
        self._ik_seed_pool.insert(0, list(r['jj']))
        del self._ik_seed_pool[6:]

        tag = '降级' if degraded else '最优'
        resp.success = True
        resp.message = ('[%s] 距离 %.3fm(偏好%.3f) 倾斜%.0f° 方位%.0f° 滚转%.0f° '
                        'Δq=%.2f 限位余量%.0f%% 局部最优=%s%s'
                        % (tag, r['D'], D_pref, r['tilt'], r['az'], r['roll'],
                           r['dq'], r['margin'] * 100, local_opt,
                           (' | 原因: ' + reason) if reason else ''))
        return resp

    def _write_plan_report(self, rec):
        import json as _json
        import os as _os
        try:
            _os.makedirs(self.plan_report_dir, exist_ok=True)
            path = _os.path.join(self.plan_report_dir, 'plan_%s.json' % rec.get('id'))
            with open(path, 'w', encoding='utf-8') as f:
                _json.dump(rec, f, ensure_ascii=False, indent=2)
            self.get_logger().info('规划报告: ' + path)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn('写规划报告失败: %s' % e)

    def cb_goto_centered(self, req, resp):
        """跳转法：直接解算"码居中"的目标相机位姿并跳过去。

        适用于大偏角目标——增量修正会在某些方向上推不动（IK 无解），
        而"直接求目标位姿"能一次到达。优先小倾斜、小关节变化。
        """
        log = []
        it = 0
        while it < self.goto_iters:
            # 先等一帧"运动之后的新帧"；停更不消耗轮数（否则相机一卡就整轮报废）
            ok = False
            for _ in range(20):
                ok, msg, info = self._detect()
                if ok or '图像陈旧' not in msg:
                    break
                time.sleep(0.5)
            it += 1
            if not ok:
                resp.success = False
                resp.message = f'第{it}轮: {msg}'
                return resp
            err = float(np.hypot(*info['error_px']))
            Z = float(info['p_cam'][2])
            log.append('#%d err=%.1fpx Z=%.3fm' % (it, err, Z))
            self.get_logger().info('goto_centered: ' + log[-1])
            if err <= self.tol_px:
                resp.success = True
                resp.message = ('已居中(跳转法): %.2fpx, Z=%.3fm; ' % (err, Z)) + ' / '.join(log)
                return resp
            try:
                T_bc = self._lookup(self.base_frame, self._active_cam_frame)
                T_lc = self._lookup(self.tool_frame, self._active_cam_frame)
            except Exception as e:  # noqa: BLE001
                resp.success = False
                resp.message = f'TF 不可用: {e}'
                return resp
            cam = T_bc[:3, 3].copy()
            R_bc = T_bc[:3, :3].copy()
            marker = cam + R_bc @ np.asarray(info['p_cam'], np.float64)
            d_now = float(np.linalg.norm(cam - marker))
            D = self.target_distance if self.target_distance > 0 else d_now
            nd0 = cam - marker
            n0 = float(np.linalg.norm(nd0))
            nd0 = nd0 / n0 if n0 > 1e-6 else (R_bc @ np.array([0.0, 0.0, 1.0]))
            a1 = np.cross(nd0, [0.0, 0.0, 1.0])
            if np.linalg.norm(a1) < 1e-6:
                a1 = np.cross(nd0, [0.0, 1.0, 0.0])
            a1 = a1 / np.linalg.norm(a1)
            a2 = np.cross(nd0, a1)
            z_cur = R_bc @ np.array([0.0, 0.0, 1.0])
            cur = self._joints() or [0.0] * 6
            seeds = [cur] + list(self._ik_seed_pool) + [[0.0] * 6]
            best = None
            stop = False
            for tilt in self.goto_tilts:
                for az in range(0, 360, 45):
                    th, ph = np.radians(tilt), np.radians(az)
                    nd = (np.cos(th) * nd0
                          + np.sin(th) * (np.cos(ph) * a1 + np.sin(ph) * a2))
                    nd = nd / np.linalg.norm(nd)
                    cam_t = marker + D * nd
                    zdir = -nd
                    R0 = self._rot_between(z_cur, zdir) @ R_bc
                    for roll in self.goto_rolls:
                        cr, sr = np.cos(np.radians(roll)), np.sin(np.radians(roll))
                        R = R0 @ np.array([[cr, -sr, 0.0], [sr, cr, 0.0],
                                           [0.0, 0.0, 1.0]])
                        T = np.eye(4)
                        T[:3, :3] = R
                        T[:3, 3] = cam_t
                        T_bl = T @ np.linalg.inv(T_lc)
                        sols = self._ik_solve_all(self._pose_from_T(T_bl), seeds,
                                                  timeout=self.goto_ik_timeout)
                        pick = self._pick_solution(sols)
                        if pick is not None:
                            jj, dq, mg = pick
                            if best is None or (round(mg, 3), -dq) > (round(best[3], 3), -best[0]):
                                best = (dq, jj, tilt, az, roll, mg)
                                if dq <= self.goto_good_dq and mg >= 0.25:
                                    stop = True
                    if stop:
                        break
                if stop:
                    break
            if best is None:
                resp.success = False
                resp.message = '跳转法无可行 IK 解(多倾斜/多滚转/多初值均失败): ' + ' / '.join(log)
                return resp
            dq, jj, tilt, az, roll, mg = best
            if dq > self.goto_jump_limit:
                resp.success = False
                resp.message = ('跳转需 Δq=%.2frad 超上限 %.2f，放弃; '
                                % (dq, self.goto_jump_limit)) + ' / '.join(log)
                return resp
            log.append('  → 跳转: 倾斜%d° 方位%d° roll%.0f° Δq=%.2frad 余量%.0f%%'
                       % (tilt, az, roll, dq, mg * 100))
            self.get_logger().info('goto_centered: ' + log[-1])
            if not self._movej(jj, target_T=None):
                resp.success = False
                resp.message = '跳转执行未完成; ' + ' / '.join(log)
                return resp
            self._ik_seed_pool.insert(0, jj)
            del self._ik_seed_pool[6:]
        ok, msg, info = self._detect()
        if ok:
            err = float(np.hypot(*info['error_px']))
            if err <= max(2.0, self.tol_px):
                resp.success = True
                resp.message = '已居中(跳转法, 放宽至2px): %.2fpx; ' % err + ' / '.join(log)
                return resp
            resp.success = False
            resp.message = '跳转法轮数用尽, 最终 %.2fpx; ' % err + ' / '.join(log)
            return resp
        resp.success = False
        resp.message = '跳转法轮数用尽且检测失败: ' + ' / '.join(log)
        return resp

    def cb_approach(self, req, resp):
        """沿光轴逐步靠近目标距离：连续分支 + 最小关节变化，避免大幅翻转。"""
        if self.target_distance <= 0:
            resp.success = False
            resp.message = '未设置 target_distance_m（>0）'
            return resp
        log = []
        for _ in range(3):                      # 先回中，偏心会污染光轴方向
            ok, msg, info = self._detect()
            if not ok:
                resp.success = False
                resp.message = f'检测失败: {msg}'
                return resp
            if float(np.hypot(*info['error_px'])) <= self.approach_center_tol:
                break
            self._center_once(info['error_px'])
        for it in range(1, self.approach_iters + 1):
            ok, msg, info = self._detect()
            if not ok:
                resp.success = False
                resp.message = f'第{it}轮检测失败: {msg}; ' + ' / '.join(log)
                return resp
            Z = float(info['p_cam'][2])
            err = float(np.hypot(*info['error_px']))
            dz = Z - self.target_distance
            log.append('#%d err=%.1fpx Z=%.3fm 剩余%.1fcm' % (it, err, Z, dz * 100))
            self.get_logger().info('approach: ' + log[-1])
            if dz <= self.dist_tol:
                resp.success = True
                resp.message = ('已到目标距离: Z=%.3fm(目标%.3fm), 偏心 %.1fpx; '
                                % (Z, self.target_distance, err) + ' / '.join(log))
                return resp
            try:
                T_bc = self._lookup(self.base_frame, self._active_cam_frame)
                T_lc = self._lookup(self.tool_frame, self._active_cam_frame)
            except Exception as e:  # noqa: BLE001
                resp.success = False
                resp.message = f'TF 不可用: {e}'
                return resp
            cur = self._joints()
            if cur is None:
                resp.success = False
                resp.message = '拿不到 /joint_states'
                return resp
            cam_pos = T_bc[:3, 3].copy()
            R_bc = T_bc[:3, :3].copy()
            marker = cam_pos + R_bc @ np.asarray(info['p_cam'], np.float64)
            u = marker - cam_pos
            u = u / float(np.linalg.norm(u))
            D_next = max(self.target_distance, Z - self.approach_step_m)
            best = None
            seeds = [cur] + list(self._ik_seed_pool) + [[0.0] * 6]
            for roll in self.approach_rolls:
                cr, sr = np.cos(np.radians(roll)), np.sin(np.radians(roll))
                Rz = np.array([[cr, -sr, 0.0], [sr, cr, 0.0], [0.0, 0.0, 1.0]])
                R_aim = self._rot_between(R_bc @ np.array([0.0, 0.0, 1.0]), u)
                T_bc_t = np.eye(4)
                T_bc_t[:3, :3] = R_aim @ R_bc @ Rz
                T_bc_t[:3, 3] = marker - u * D_next
                T_bl_t = T_bc_t @ np.linalg.inv(T_lc)
                for jj, dq in self._ik_solve_all(self._pose_from_T(T_bl_t), seeds):
                    if best is None or dq < best[0]:
                        best = (dq, jj, roll)
            if best is None:
                resp.success = False
                resp.message = ('IK 无解：Z=%.3fm 处需到达目标距离 %.0fcm，当前构型不可达'
                                % (Z, D_next * 100) + '; ' + ' / '.join(log))
                return resp
            dq, jj, roll = best
            if dq > self.approach_joint_limit:
                resp.success = True
                resp.message = ('已到当前构型可达的最近处: Z=%.3fm（目标 %.3fm, 差 %.0fcm）。'
                                '再靠近需关节变化 %.2frad(超上限 %.2f)，属大幅重构/翻转，已停止。'
                                % (Z, self.target_distance, dz * 100, dq,
                                   self.approach_joint_limit) + ' / '.join(log))
                return resp
            log.append('  → 前进到 %.1fcm (roll %.0f°, Δqmax %.2frad) %s' % (
                D_next * 100, roll, dq, np.array2string(np.array(jj), precision=3)))
            self.get_logger().info('approach: ' + log[-1])
            if not self._movej(jj):
                resp.success = False
                resp.message = '关节运动未完成(IK 解已下发但未到位); ' + ' / '.join(log)
                return resp
            self._ik_seed_pool.insert(0, jj)
            del self._ik_seed_pool[6:]
        resp.success = False
        resp.message = '轮数用尽; ' + ' / '.join(log)
        return resp

    # ---------------- 保持居中 (track) ----------------
    def cb_track_start(self, req, resp):
        if self._track_thread is not None and self._track_thread.is_alive():
            resp.success = True
            resp.message = 'track 已在运行'
            return resp
        self._track_stop.clear()
        self._track_state.update({'running': True, 'iters': 0, 'err_px': None,
                                  'last_id': None, 'note': 'started'})
        self._track_thread = threading.Thread(target=self._track_loop, daemon=True)
        self._track_thread.start()
        resp.success = True
        resp.message = (f'已开始保持居中: {self.track_rate}Hz, 死区 '
                        f'{self.track_deadband}px, 单步≤{self.track_max_step*1000:.0f}mm, '
                        f'丢失 {self.track_lost_timeout}s 自动停止')
        return resp

    def cb_track_stop(self, req, resp):
        self._track_stop.set()
        if self._track_thread is not None:
            self._track_thread.join(timeout=3.0)
        self._track_state['running'] = False
        st = self._track_state
        resp.success = True
        resp.message = (f'已停止: 迭代 {st["iters"]} 次, 最后偏差 '
                        f'{st["err_px"] if st["err_px"] is not None else "?"}px, '
                        f'最后标识 {st["last_id"]}, 结束原因: {st["note"]}')
        return resp

    def cb_track_status(self, req, resp):
        st = self._track_state
        running = self._track_thread is not None and self._track_thread.is_alive()
        resp.success = True
        resp.message = (f'track running={running}, 迭代 {st["iters"]}, '
                        f'最后偏差 {st["err_px"]}px, 最后标识 {st["last_id"]}, '
                        f'note={st["note"]}')
        return resp

    def _track_loop(self):
        """保持目标在画面中心：小步、带死区、目标丢失自动停。"""
        period = 1.0 / max(0.5, self.track_rate)
        lost_t0 = None
        while not self._track_stop.is_set():
            t0 = time.time()
            try:
                ok, msg, info = self._detect()
            except Exception as e:  # noqa: BLE001
                import traceback
                self.get_logger().error(f'track 检测异常: {e}\n{traceback.format_exc()}')
                self._track_state['note'] = f'检测异常: {e}'
                break
            st = self._track_state
            if not ok:
                if lost_t0 is None:
                    lost_t0 = time.time()
                st['note'] = f'目标丢失: {msg}'
                if time.time() - lost_t0 > self.track_lost_timeout:
                    self.get_logger().warn('track: 目标持续丢失，自动停止')
                    st['note'] = '目标丢失自动停止'
                    break
                time.sleep(0.1)
                continue
            lost_t0 = None
            st['iters'] += 1
            st['last_id'] = info.get('id', info.get('type', ''))
            du, dv = info['error_px']
            err = float(np.hypot(du, dv))
            st['err_px'] = round(err, 2)
            # Z 必须在这里先取：_detect() 已经把滤波后的深度写进 self._z_filt。
            # 原来这里直接用 Z，而 Z 要到下面 _tool_offset_cmd() 才赋值 —— 首次进死区
            # 就 NameError，track 线程静默死掉（track_start/stop 那条路径）。
            Z = self._z_filt if self._z_filt is not None else float(info['p_cam'][2])
            dz_err = abs(Z - self.target_distance) if self.target_distance > 0 else 0.0
            if err <= self.track_deadband and dz_err <= self.dist_tol:
                st['note'] = f'已在死区内(保持) Z={Z:.3f}m'
                time.sleep(period)
                continue
            self.get_logger().info(
                f'track #{st["iters"]}: 偏差 {err:.1f}px 目标ID {st["last_id"]}')
            d_tool, _, Z = self._tool_offset_cmd(info)
            n = float(np.linalg.norm(d_tool))
            if n > self.track_max_step:
                d_tool = d_tool * (self.track_max_step / n)
            if n < self.min_step_m:
                st['note'] = '步长低于下限(保持)'
                time.sleep(period)
                continue
            t_step = time.time()
            ok2, m2 = self._apply_offset(d_tool)
            self.get_logger().info(
                f'track #{st["iters"]}: 步长 {n*1000:.1f}mm 用时 {time.time()-t_step:.1f}s '
                f'-> {"成功" if ok2 else "失败"}: {m2}')
            st['note'] = ('移动 ' + m2) if ok2 else ('运动失败: ' + m2)
            time.sleep(max(0.0, period - (time.time() - t0)))
        self._track_state['running'] = False

    def cb_selfcheck(self, req, resp):
        """发 +20mm 工具系 z 偏移，比较 TF 实测位移方向。"""
        try:
            T0 = self._lookup(self.base_frame, self.tool_frame)
        except Exception as e:  # noqa: BLE001
            resp.success = False
            resp.message = f'TF 不可用: {e}'
            return resp
        ok, m = self._apply_offset(np.array([0.0, 0.0, 0.02]))
        if not ok:
            resp.success = False
            resp.message = f'自检运动失败: {m}'
            return resp
        time.sleep(self.settle)
        T1 = self._lookup(self.base_frame, self.tool_frame)
        d_actual = T1[:3, 3] - T0[:3, 3]
        d_expect = T0[:3, :3] @ np.array([0.0, 0.0, 0.02])
        cosang = float(np.dot(d_actual, d_expect) /
                       (np.linalg.norm(d_actual) * np.linalg.norm(d_expect) + 1e-12))
        ang = float(np.degrees(np.arccos(np.clip(cosang, -1, 1))))
        # 退回原位
        self._apply_offset(np.array([0.0, 0.0, -0.02]))
        resp.success = True
        resp.message = ('工具系自检: 实测位移 %.1fmm, 期望 %.1fmm, 方向夹角 %.1f° '
                        '(夹角接近0说明控制器工具系与TF的%s一致)' % (
                            np.linalg.norm(d_actual) * 1000,
                            np.linalg.norm(d_expect) * 1000, ang, self.tool_frame))
        return resp


def main(args=None):
    rclpy.init(args=args)
    node = AlignNode()
    ex = MultiThreadedExecutor(num_threads=4)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        ex.shutdown()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
