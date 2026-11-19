#!/usr/bin/env python3
"""手眼标定节点 (calib_node) —— eye-in-hand

服务（均在 /inspection/calib/ 下）：
  status          Trigger : 查看样本数/标定结果/质量
  capture_sample  Trigger : 用当前帧检测标定板 + 读当前 tool0 位姿 -> 记一个样本
  auto_collect    Trigger : 按 config/calibration_poses.yaml 逐个姿态自动移动+采样
  compute         Trigger : 用手眼算法解 T_tool_cam 并给出质量评估
  save            Trigger : 写 calibration.yaml + 广播静态 TF(tool0->camera_link)
  clear_samples   Trigger : 清空样本（含落盘文件）

话题：
  订阅 /camera/color/image_raw, /camera/color/camera_info, /tf, /tf_static
  运动: 发布 /rm_driver/movej_cmd，订阅 /rm_driver/movej_result（真机）

参数：
  board_cols/board_rows/square_size : 棋盘格内角点列数/行数/格子边长(m)
  camera_topic / camera_info_topic  : 相机话题
  base_frame/tool_frame             : base_link / tool0
  poses_file                        : 标定姿态文件（默认包内 config/calibration_poses.yaml）
  samples_file / out_file           : 样本与结果落盘路径
  move_speed / settle_time / move_timeout : 自动采集时的运动速度、稳定等待、超时
  method                            : tsai/park/horaud/andreff/daniilidis
"""
import os
import threading
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.time import Time
from cv_bridge import CvBridge
from std_srvs.srv import Trigger, SetBool
from std_msgs.msg import Bool
from sensor_msgs.msg import Image, CameraInfo, JointState
from geometry_msgs.msg import TransformStamped
from rm_ros_interfaces.msg import Movej, Jointenflag
from tf2_ros import Buffer, TransformListener
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
from ament_index_python.packages import get_package_share_directory

from inspection_pkg import calibration as calib

MOVEJ_CMD = '/rm_driver/movej_cmd'
MOVEJ_RESULT = '/rm_driver/movej_result'



class CalibNode(Node):
    def __init__(self):
        super().__init__('calib_node')
        self._io = MutuallyExclusiveCallbackGroup()
        self._srv = MutuallyExclusiveCallbackGroup()

        # 参数
        self.declare_parameter('board_cols', 6)
        self.declare_parameter('board_rows', 4)
        self.declare_parameter('square_size', 0.030)
        self.declare_parameter('camera_topic', '/camera/color/image_raw')
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('tool_frame', 'Link6')
        self.declare_parameter('camera_link_frame', 'camera_link')
        self.declare_parameter('camera_optical_frame', 'camera_color_optical_frame')
        self.declare_parameter('snapshot_file', '/tmp/calib_last.png')
        self.declare_parameter('poses_file', '')
        self.declare_parameter('samples_file', '')
        self.declare_parameter('out_file', '')
        self.declare_parameter('move_speed', 30.0)
        self.declare_parameter('settle_time', 1.5)
        self.declare_parameter('move_timeout', 60.0)
        self.declare_parameter('method', 'tsai')

        gp = self.get_parameter
        self.cols = int(gp('board_cols').value)
        self.rows = int(gp('board_rows').value)
        self.square = float(gp('square_size').value)
        self.base_frame = gp('base_frame').value
        self.tool_frame = gp('tool_frame').value
        self.cam_link = gp('camera_link_frame').value
        self.cam_optical = gp('camera_optical_frame').value
        self.snapshot_file = gp('snapshot_file').value
        self.method = gp('method').value
        self.move_speed = int(gp('move_speed').value)
        self.settle = float(gp('settle_time').value)
        self.move_timeout = float(gp('move_timeout').value)
        cfg_dir = os.path.join(os.path.expanduser('~'), '.config', 'inspection_pkg')
        self.samples_file = gp('samples_file').value or os.path.join(cfg_dir, 'calib_samples.yaml')
        self.out_file = gp('out_file').value or os.path.join(cfg_dir, 'calibration.yaml')
        self.poses_file = gp('poses_file').value or os.path.join(
            get_package_share_directory('inspection_pkg'), 'config', 'calibration_poses.yaml')

        self.objp = calib.board_object_points(self.cols, self.rows, self.square)
        self.bridge = CvBridge()
        self.latest_img = None
        self.K = None
        self.D = None
        self.samples = calib.load_samples(self.samples_file)
        self.T_result = None
        self.quality = None

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.static_tf = StaticTransformBroadcaster(self)
        self._load_saved_tf()

        # 相机订阅
        self.create_subscription(Image, gp('camera_topic').value,
                                 self._on_image, 10, callback_group=self._io)
        self.create_subscription(CameraInfo, gp('camera_info_topic').value,
                                 self._on_info, 10, callback_group=self._io)

        # 运动（真机）
        self.movej_pub = self.create_publisher(Movej, MOVEJ_CMD, 10)
        self._move_event = None
        self._move_ok = None
        self.create_subscription(Bool, MOVEJ_RESULT, self._on_move_result, 10,
                                 callback_group=self._io)
        self.joint_en = None
        self.create_subscription(Jointenflag, '/rm_driver/udp_joint_en_flag',
                                 self._on_en_flag, 10, callback_group=self._io)
        self._js_buf = deque(maxlen=80)   # (t, positions) 用于停稳检测
        self.create_subscription(JointState, '/joint_states', self._on_joints, 20,
                                 callback_group=self._io)
        self.enable_cli = self.create_client(SetBool, '/inspection/arm/set_enable')

        # 服务
        for name, cb in [('status', self.cb_status),
                         ('capture_sample', self.cb_capture),
                         ('drop_last', self.cb_drop_last),
                         ('auto_collect', self.cb_auto_collect),
                         ('compute', self.cb_compute),
                         ('save', self.cb_save),
                         ('clear_samples', self.cb_clear)]:
            self.create_service(Trigger, f'/inspection/calib/{name}', cb,
                                callback_group=self._srv)

        self.get_logger().info(
            f'calib_node 就绪: 棋盘格 {self.cols}x{self.rows} 方格 {self.square*1000:.1f}mm, '
            f'已载入样本 {len(self.samples)}, 姿态文件 {self.poses_file}')

    # ---------------- 回调 ----------------
    def _on_image(self, msg):
        self.latest_img = msg

    def _on_info(self, msg):
        self.K = np.array(msg.k, np.float64).reshape(3, 3)
        self.D = np.array(msg.d, np.float64)

    def _on_move_result(self, msg):
        self._move_ok = msg.data
        if self._move_event is not None:
            self._move_event.set()

    def _on_en_flag(self, msg):
        self.joint_en = list(msg.joint_en_flag)

    def _on_joints(self, msg):
        self._js_buf.append((time.time(), list(msg.position)))

    def _is_still(self, window=0.4, tol=3e-3):
        """最近 window 秒内各关节变化 < tol 弧度 视为停稳；数据不足时放行。"""
        if len(self._js_buf) < 5:
            return True
        t_now = self._js_buf[-1][0]
        recent = [p for (t, p) in self._js_buf if t_now - t <= window]
        if len(recent) < 3:
            return True
        arr = np.array(recent, np.float64)
        return bool(np.max(arr.max(axis=0) - arr.min(axis=0)) < tol)

    def _ensure_enabled(self):
        """运动前确保关节已使能（通过 arm_node 的 set_enable 服务）。"""
        if self.joint_en and all(self.joint_en):
            return True
        if not self.enable_cli.wait_for_service(timeout_sec=5.0):
            self.get_logger().warn('set_enable 服务不可用，直接尝试运动')
            return False
        ev = threading.Event()
        box = {}

        def _done(f):
            try:
                box['r'] = f.result().success
            except Exception:  # noqa: BLE001
                box['r'] = False
            ev.set()

        req = SetBool.Request()
        req.data = True
        fut = self.enable_cli.call_async(req)
        fut.add_done_callback(_done)
        if ev.wait(timeout=15.0) and box.get('r'):
            self.get_logger().info('自动采集前已确保关节使能')
            return True
        self.get_logger().warn('使能请求未成功，继续尝试运动（可能失败）')
        return False

    # ---------------- 工具 ----------------
    def _lookup(self, target, source):
        return calib.matrix_from_transform(
            self.tf_buffer.lookup_transform(target, source, Time()))

    def _snapshot(self, vis, text, ok):
        """保存带标注的当前帧，供人工确认（viewer 会弹窗显示）。"""
        try:
            img = vis.copy()
            color = (0, 200, 0) if ok else (0, 0, 255)
            cv2.putText(img, text, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                        (0, 0, 0), 4, cv2.LINE_AA)
            cv2.putText(img, text, (12, 34), cv2.FONT_HERSHEY_SIMPLEX, 0.9,
                        color, 2, cv2.LINE_AA)
            cv2.imwrite(self.snapshot_file, img)
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'标注图保存失败: {e}')

    def _capture_once(self):
        """返回 (ok, message, sample|None)。"""
        if not self._is_still():
            return False, '机械臂未停稳（静止后再采集）', None
        if self.latest_img is None:
            return False, '尚无图像（相机未启动?）', None
        if self.K is None:
            return False, '尚无 camera_info（内参）', None
        img = self.bridge.imgmsg_to_cv2(self.latest_img, desired_encoding='bgr8')
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners = calib.detect_chessboard(gray, self.cols, self.rows)
        if corners is None:
            msg = f'未检测到标定板（{self.cols}x{self.rows} 内角点）'
            self._snapshot(img, 'NG: no board', False)
            return False, msg, None
        try:
            T_cam_target, err = calib.target_to_cam(corners, self.objp, self.K, self.D)
        except Exception as e:  # noqa: BLE001
            self._snapshot(img, 'NG: solvePnP fail', False)
            return False, f'solvePnP 失败: {e}', None
        try:
            T_base_tool = self._lookup(self.base_frame, self.tool_frame)
        except Exception as e:  # noqa: BLE001
            self._snapshot(img, 'NG: TF fail', False)
            return False, f'TF 不可用({self.base_frame}<-{self.tool_frame}): {e}', None
        s = {'T_base_tool': T_base_tool, 'T_cam_target': T_cam_target,
             'reproj_err_px': err}
        vis = img.copy()
        cv2.drawChessboardCorners(
            vis, (self.cols, self.rows),
            corners.reshape(-1, 1, 2).astype('float32'), True)
        text = f'#{len(self.samples) + 1}  reproj {err:.2f}px  OK'
        self._snapshot(vis, text, err < 1.0)
        return True, f'采样成功 #{len(self.samples) + 1} 重投影 {err:.3f}px', s

    def _move_to(self, joints):
        msg = Movej()
        msg.joint = [float(x) for x in joints]
        msg.speed = int(self.move_speed)
        msg.dof = len(joints)
        msg.trajectory_connect = 0
        msg.block = True
        self._move_ok = None
        self._move_event = threading.Event()
        self.movej_pub.publish(msg)
        if not self._move_event.wait(timeout=self.move_timeout):
            self.get_logger().warn('自动采集: 运动结果超时')
            return False
        return bool(self._move_ok)

    # ---------------- 服务 ----------------
    def cb_status(self, req, resp):
        lines = [f'samples: {len(self.samples)}',
                 f'board: {self.cols}x{self.rows} square={self.square*1000:.1f}mm',
                 f'poses_file: {self.poses_file}',
                 f'samples_file: {self.samples_file}',
                 f'out_file: {self.out_file}']
        if self.quality:
            lines.append('quality: t_max_err=%.4fm r_max_err=%.3fdeg' % (
                self.quality['t_max_err_m'], self.quality['r_max_err_deg']))
        else:
            lines.append('result: 未计算')
        resp.success = True
        resp.message = '; '.join(lines)
        return resp

    def cb_capture(self, req, resp):
        ok, msg, sample = self._capture_once()
        if not ok:
            resp.success = False
            resp.message = msg
            return resp
        self.samples.append(sample)
        calib.save_samples(self.samples_file, self.samples)
        resp.success = True
        resp.message = f'{msg}（共 {len(self.samples)} 个样本，已保存）'
        return resp

    def cb_clear(self, req, resp):
        self.samples = []
        self.T_result = None
        self.quality = None
        calib.save_samples(self.samples_file, self.samples)
        resp.success = True
        resp.message = '样本已清空'
        return resp

    def cb_drop_last(self, req, resp):
        if not self.samples:
            resp.success = False
            resp.message = '没有可删除的样本'
            return resp
        self.samples.pop()
        calib.save_samples(self.samples_file, self.samples)
        resp.success = True
        resp.message = f'已删除最后一条样本，剩余 {len(self.samples)} 条'
        return resp

    def cb_compute(self, req, resp):
        try:
            r = calib.resolve_ambiguity(self.samples, self.cols, self.rows,
                                        self.square, self.method)
        except Exception as e:  # noqa: BLE001
            resp.success = False
            resp.message = f'计算失败: {e}'
            return resp
        self.T_result = r['T']
        self.quality = r['quality']
        self.flips = r['flips']
        self.inliers = r['inliers']
        q = r['quality']
        n_flip = sum(1 for f, i in zip(r['flips'], range(len(r['flips'])))
                     if f)
        self.get_logger().info('逐样本结果（idx/翻转/平移mm/姿态deg/是否内点）:')
        for (i, dt, dr, rp) in r['errors']:
            self.get_logger().info(
                '  #%d %s %7.2fmm %6.3fdeg %s (reproj %.2fpx)' % (
                    i, '翻转180°' if r['flips'][i] else '正常   ',
                    dt * 1000, dr, '内点' if i in r['inliers'] else '剔除', rp))
        resp.success = True
        resp.message = (
            '%s: 样本 %d, 内点 %d, 其中翻转180° %d; 板在base下最大平移 %.1fmm, '
            '最大姿态 %.3fdeg; T_tool_cam 平移 [%.4f %.4f %.4f]' % (
                self.method, len(self.samples), len(r['inliers']), n_flip,
                q['t_max_err_m'] * 1000, q['r_max_err_deg'],
                r['T'][0, 3], r['T'][1, 3], r['T'][2, 3]))
        return resp

    def cb_auto_collect(self, req, resp):
        data = calib.load_yaml(self.poses_file, {}) or {}
        poses = [p['joints'] for p in data.get('poses', []) if p.get('joints')]
        if not poses:
            resp.success = False
            resp.message = f'姿态文件为空或不存在: {self.poses_file}（请填写 poses[].joints）'
            return resp
        self._ensure_enabled()
        ok_cnt, fail_cnt = 0, 0
        for i, joints in enumerate(poses, 1):
            self.get_logger().info(f'自动采集 {i}/{len(poses)}: 运动到姿态')
            if not self._move_to(joints):
                fail_cnt += 1
                self.get_logger().warn(f'姿态 {i} 运动失败/超时，跳过')
                continue
            time.sleep(self.settle)
            ok, msg, sample = self._capture_once()
            if ok:
                self.samples.append(sample)
                calib.save_samples(self.samples_file, self.samples)
                ok_cnt += 1
                self.get_logger().info(f'  姿态 {i}: {msg}')
            else:
                fail_cnt += 1
                self.get_logger().warn(f'  姿态 {i}: {msg}')
        resp.success = ok_cnt > 0
        resp.message = f'自动采集完成: 成功 {ok_cnt} / 失败 {fail_cnt}，累计样本 {len(self.samples)}'
        return resp

    def cb_save(self, req, resp):
        if self.T_result is None:
            resp.success = False
            resp.message = '尚未计算，请先调用 compute'
            return resp
        # T_tool_cam(=T_tool_optical) 与摄像机组装关系组合出 tool0->camera_link
        T_tool_link = self.T_result
        try:
            T_optical_link = self._lookup(self.cam_optical, self.cam_link)  # T_optical<-link
            T_tool_link = self.T_result @ T_optical_link
        except Exception as e:  # noqa: BLE001
            self.get_logger().warn(f'未能取到 {self.cam_optical}<-{self.cam_link}，'
                                   f'直接以 optical 作为子坐标系: {e}')
        board = {'type': 'chessboard', 'cols': self.cols, 'rows': self.rows,
                 'square_size': self.square}
        path = calib.save_result(self.out_file, self.T_result, self.quality,
                                 self.method, board, self.tool_frame, self.cam_link,
                                 T_tf=T_tool_link)
        self._broadcast_tf(T_tool_link)
        resp.success = True
        resp.message = f'已保存 {path} 并广播静态TF {self.tool_frame}->{self.cam_link}'
        return resp

    def _broadcast_tf(self, T):
        ts = TransformStamped()
        ts.header.stamp = self.get_clock().now().to_msg()
        ts.header.frame_id = self.tool_frame
        ts.child_frame_id = self.cam_link
        ts.transform.translation.x = float(T[0, 3])
        ts.transform.translation.y = float(T[1, 3])
        ts.transform.translation.z = float(T[2, 3])
        x, y, z, w = calib.matrix_to_quaternion(T[:3, :3])
        ts.transform.rotation.x = x
        ts.transform.rotation.y = y
        ts.transform.rotation.z = z
        ts.transform.rotation.w = w
        self.static_tf.sendTransform(ts)

    def _load_saved_tf(self):
        """启动时从标定文件恢复并广播静态 TF。"""
        data = calib.load_yaml(self.out_file, {}) or {}
        tf = data.get('tf', {})
        if tf.get('matrix'):
            self._broadcast_tf(np.array(tf['matrix'], np.float64))
            self.get_logger().info(
                f'已从 {self.out_file} 恢复静态TF {tf.get("parent")}->{tf.get("child")}')


def main(args=None):
    rclpy.init(args=args)
    node = CalibNode()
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
