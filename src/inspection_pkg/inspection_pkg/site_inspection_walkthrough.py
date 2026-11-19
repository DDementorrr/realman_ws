#!/usr/bin/env python3
"""手动逐点拍摄与完整记录，供自动流程复用；本模块不发布运动指令。"""
import argparse
from collections import deque
from datetime import datetime
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, JointState
from rclpy.parameter import Parameter
from rclpy.parameter import parameter_value_to_python
from rcl_interfaces.srv import GetParameters, SetParameters
from std_srvs.srv import Trigger
from scipy.spatial.transform import Rotation
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml

from inspection_pkg.capture_artifacts import save_capture_images

JOINTS = [f'joint{i}' for i in range(1, 7)]


def matrix_from_transform(msg):
    t = np.eye(4)
    t[:3, 3] = [msg.translation.x, msg.translation.y, msg.translation.z]
    t[:3, :3] = Rotation.from_quat([msg.rotation.x, msg.rotation.y,
                                    msg.rotation.z, msg.rotation.w]).as_matrix()
    return t


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def aim_camera_at(target, distance, up=np.array([0., 0., 1.])):
    z_axis = target / np.linalg.norm(target)
    y_down = -up + np.dot(up, z_axis) * z_axis
    if np.linalg.norm(y_down) < 1e-6:
        up = np.array([0., 1., 0.])
        y_down = -up + np.dot(up, z_axis) * z_axis
    y_down /= np.linalg.norm(y_down)
    x_right = np.cross(y_down, z_axis)
    x_right /= np.linalg.norm(x_right)
    camera = np.eye(4)
    camera[:3, :3] = np.column_stack((x_right, y_down, z_axis))
    camera[:3, 3] = target - distance * z_axis
    return camera


class Walkthrough:
    def __init__(self, cfg, output):
        self.node = rclpy.create_node('site_inspection_walkthrough')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self.node)
        self.bridge = CvBridge()
        self.cfg = cfg
        self.output = output
        self.latest_info = None
        self.latest_color = None
        self.color_history = deque(maxlen=30)
        self.latest_depth = None
        self.latest_annotated = None
        self.observations = []
        self.observation_history = deque(maxlen=200)
        self.depth_history = deque(maxlen=30)
        self.annotated_history = deque(maxlen=30)
        self.joints = deque(maxlen=3000)
        self.last_image_receive = 0.0
        self.last_color_stamp = None
        self.goal_pose_pub = self.node.create_publisher(
            PoseStamped, '/manipulation/rm65b/set_goal_pose', 10)
        self.goal_joints_pub = self.node.create_publisher(
            JointState, '/manipulation/rm65b/set_goal_joints', 10)
        self.align_get_params = self.node.create_client(GetParameters, '/align_node/get_parameters')
        self.align_set_params = self.node.create_client(SetParameters, '/align_node/set_parameters')
        self.plan_best_pose = self.node.create_client(
            Trigger, '/inspection/vision/plan_best_pose')
        self.node.create_subscription(CameraInfo, '/camera/color/camera_info',
                                      self.on_info, 5)
        self.node.create_subscription(Image, '/camera/color/image_raw',
                                      self.on_color, 5)
        self.node.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw',
                                      self.on_depth, 5)
        self.node.create_subscription(Image, '/commissioning/aruco/image',
                                      self.on_annotated, 5)
        self.node.create_subscription(String, '/commissioning/aruco/observations',
                                      self.on_observations, 10)
        self.node.create_subscription(JointState, '/joint_states',
                                      self.on_joints, 100)

    def on_info(self, msg): self.latest_info = msg
    def on_color(self, msg):
        self.latest_color = msg
        self.color_history.append(msg)
        self.last_image_receive = time.monotonic()
        self.last_color_stamp = stamp_seconds(msg.header.stamp)
    def on_depth(self, msg):
        self.latest_depth = msg
        self.depth_history.append(msg)
    def on_annotated(self, msg):
        self.latest_annotated = msg
        self.annotated_history.append(msg)
    def on_observations(self, msg):
        try:
            self.observations = json.loads(msg.data)
            self.observation_history.extend(self.observations)
        except (TypeError, json.JSONDecodeError): self.observations = []
    def on_joints(self, msg): self.joints.append(msg)

    def spin(self, seconds=0.25):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.03)

    def publish_home(self):
        self.publish_joints(self.cfg['home_joint_state_rad'])

    def publish_joints(self, positions):
        msg = JointState()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.name = JOINTS
        msg.position = list(map(float, positions))
        self.goal_joints_pub.publish(msg)

    def plan_marker_view(self, marker_id):
        if (not self.align_get_params.wait_for_service(timeout_sec=2.0) or
                not self.align_set_params.wait_for_service(timeout_sec=2.0)):
            raise RuntimeError('align_node 参数服务未就绪；不能按 plan_best_pose 选取视点')
        if not self.plan_best_pose.wait_for_service(timeout_sec=2.0):
            raise RuntimeError('/inspection/vision/plan_best_pose 服务未就绪')
        get_req = GetParameters.Request()
        get_req.names = ['target_type', 'aruco_id', 'plan_execute', 'plan_report_dir']
        old_msg = self._await(self.align_get_params.call_async(get_req))
        if len(old_msg.values) != 4:
            raise RuntimeError('无法读取 target_type / aruco_id / plan_execute / plan_report_dir')
        old_target_type, old_aruco_id, old_execute, report_dir = (
            parameter_value_to_python(x) for x in old_msg.values)
        set_req = SetParameters.Request()
        set_req.parameters = [Parameter('target_type', value='aruco').to_parameter_msg(),
                              Parameter('aruco_id', value=int(marker_id)).to_parameter_msg(),
                              Parameter('plan_execute', value=False).to_parameter_msg()]
        try:
            changed = self._await(self.align_set_params.call_async(set_req))
            if not all(x.successful for x in changed.results):
                raise RuntimeError('无法将 plan_best_pose 切换到仅选解模式')
            verify_req = GetParameters.Request(); verify_req.names = ['plan_execute']
            verify = self._await(self.align_get_params.call_async(verify_req))
            if len(verify.values) != 1 or parameter_value_to_python(verify.values[0]):
                raise RuntimeError('plan_execute 未确认关闭；拒绝调用，避免服务直接移动')
            report = Path(report_dir)/f'plan_{marker_id}.json'
            old_mtime = report.stat().st_mtime_ns if report.exists() else 0
            response = self._await(self.plan_best_pose.call_async(Trigger.Request()), timeout=220.0)
            if not response.success:
                raise RuntimeError(response.message or 'plan_best_pose 未找到候选')
            if not report.is_file() or report.stat().st_mtime_ns <= old_mtime:
                raise RuntimeError('服务成功但没有生成本次新候选报告')
            record = json.loads(report.read_text())
            if not record.get('ok') or int(record.get('id', -1)) != marker_id:
                raise RuntimeError('候选报告ID/状态与请求不符')
            joints = record.get('joints', [])
            if len(joints) != 6 or not np.isfinite(joints).all():
                raise RuntimeError('候选报告缺少有限的六轴关节解')
            local = self.output/f'plan_best_pose_id_{marker_id}.json'
            local.write_text(json.dumps(dict(response=response.message, candidate=record),
                                        ensure_ascii=False, indent=2)+'\n')
            self.publish_joints(joints)
            return response.message
        finally:
            restore_req = SetParameters.Request()
            restore_req.parameters = [Parameter('target_type', value=old_target_type).to_parameter_msg(),
                                      Parameter('aruco_id', value=old_aruco_id).to_parameter_msg(),
                                      Parameter('plan_execute', value=old_execute).to_parameter_msg()]
            try:
                restored = self._await(self.align_set_params.call_async(restore_req))
                if not all(x.successful for x in restored.results):
                    raise RuntimeError('恢复请求被拒绝')
            except Exception as exc:
                self.node.get_logger().error(
                    f'恢复 align_node 临时参数失败：{exc}；请停止此节点并检查 target_type / aruco_id / plan_execute')

    def _await(self, future, timeout=10.0):
        deadline = time.monotonic()+timeout
        while rclpy.ok() and not future.done() and time.monotonic()<deadline:
            rclpy.spin_once(self.node, timeout_sec=0.03)
        if not future.done():
            raise RuntimeError('等待 ROS 参数或服务响应超时')
        return future.result()

    def publish_marker_view(self, marker_id):
        base_marker = np.array(self.cfg['markers'][marker_id], dtype=float)
        base_camera = aim_camera_at(base_marker, float(self.cfg['view_distance_m']))
        base_link_camera = self.link_camera_transform()
        base_link = base_camera @ np.linalg.inv(base_link_camera)
        msg = PoseStamped()
        msg.header.frame_id = 'base_link'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, base_link[:3, 3])
        q = Rotation.from_matrix(base_link[:3, :3]).as_quat()
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = map(float, q)
        self.goal_pose_pub.publish(msg)
        return msg

    def link_camera_transform(self):
        calibration = yaml.safe_load(Path(get_package_share_directory('rm_description'),
                                          'config/d455_deployed_calibration.yaml').read_text())
        t = calibration['transforms']
        return np.array(t['mount']['matrix']) @ np.array(t['color_optical']['matrix'])

    def wait_for_capture_inputs(self):
        previous_stamp = self.last_color_stamp
        deadline = time.monotonic() + 3.0
        while rclpy.ok() and time.monotonic() < deadline:
            self.spin(0.1)
            fresh = self.latest_color is not None and self.last_image_receive >= time.monotonic() - 0.5
            is_new = self.last_color_stamp is not None and (
                previous_stamp is None or self.last_color_stamp > previous_stamp)
            if fresh and is_new:
                break
        else:
            # 无新帧时保留已有帧及真实时间戳，后处理可自行判断时效。
            if self.latest_color is None:
                raise RuntimeError('相机没有任何RGB帧')
        if self.latest_info is None:
            raise RuntimeError('等待/camera/color/camera_info')
        return self.latest_color

    def capture(self, label, marker_id=None, require_marker=False, view_tier=None,
                quality_warnings=False):
        # 兼容旧调用的两个质量参数，不再用于筛选、重拍或终止作业。
        image = self.wait_for_capture_inputs()
        stamp = stamp_seconds(image.header.stamp)
        # 仅等候时间戳关联数据，不等待识别通过，不评价采集内容。
        issues=[]
        deadline = time.monotonic()+1.0
        while time.monotonic()<deadline:
            tf_ready = self.tf.can_transform('base_link', 'Link6', Time.from_msg(image.header.stamp))
            depth_ready = any(abs(stamp_seconds(m.header.stamp)-stamp)<.02 for m in self.depth_history)
            if tf_ready and depth_ready: break
            self.spin(.03)
        try:
            tf_msg = self.tf.lookup_transform('base_link', 'Link6', Time.from_msg(image.header.stamp))
            q = matrix_from_transform(tf_msg.transform)
        except Exception as exc:
            q = None
            issues.append('image_time_tf_missing:'+type(exc).__name__)
        nearest = min(self.joints, key=lambda m: abs(stamp_seconds(m.header.stamp)-stamp), default=None)
        if nearest is None or abs(stamp_seconds(nearest.header.stamp)-stamp) > 0.1:
            issues.append('joint_feedback_not_synchronous')
        found = [x for x in self.observation_history
                 if abs(float(x.get('stamp_s', -10))-stamp) < .02
                 and (marker_id is None or x.get('id') == marker_id)]
        depth = min(self.depth_history, key=lambda m: abs(stamp_seconds(m.header.stamp)-stamp), default=None)
        if depth is None or abs(stamp_seconds(depth.header.stamp)-stamp)>=.02:
            issues.append('synchronous_depth_missing')
        color = self.bridge.imgmsg_to_cv2(image, 'bgr8')
        stem = f'{len(list(self.output.glob("*_rgb.png"))) + 1:03d}_{label}'
        depth_pixels=(self.bridge.imgmsg_to_cv2(depth,'passthrough')
            if depth is not None and abs(stamp_seconds(depth.header.stamp)-stamp)<.1 else None)
        artifacts=save_capture_images(self.output,stem,color,depth_pixels,
            depth.encoding if depth is not None else None,self.latest_info.k,self.latest_info.d)
        data = dict(label=label, marker_id=marker_id, image_stamp_s=stamp,
                    frame=image.header.frame_id, image_size=[image.width, image.height],
                    camera_info=dict(k=list(self.latest_info.k), d=list(self.latest_info.d),
                                     distortion_model=self.latest_info.distortion_model),
                    joint_stamp_s=stamp_seconds(nearest.header.stamp) if nearest is not None else None,
                    joint_positions=dict(zip(nearest.name, nearest.position)) if nearest is not None else None,
                    base_link_to_Link6_at_image=q.tolist() if q is not None else None,
                    marker_observations=found,
                    collection_issues=issues,
                    selected_view=view_tier,
                    **artifacts,
                    depth_stamp_s=stamp_seconds(depth.header.stamp) if depth is not None else None,
                    depth_encoding=depth.encoding if depth is not None else None,
                    marker_observation_status=('detected_in_saved_rgb' if any(
                        marker_id is None or o['id']==marker_id for o in artifacts['aruco_detections'])
                        else 'not_detected_in_saved_rgb'),
                    position_provenance=self.cfg.get('status'),
                    note='保存采集帧、原始时间戳及关联反馈；照片质量由独立后处理判断。')
        (self.output/f'{stem}.json').write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n')
        print(f'已记录 {label}: {self.output}/{stem}_rgb.png')
        return data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--targets', type=Path, default=None)
    parser.add_argument('--viewpoint-source', choices=['plan-best-pose', 'provisional-map'],
                        default='plan-best-pose')
    parser.add_argument('--accept-provisional-base-poses', action='store_true')
    parser.add_argument('--skip-home-start', action='store_true')
    args = parser.parse_args()
    default_cfg = Path(get_package_share_directory('inspection_pkg'), 'config/site_markers_base_provisional.yaml')
    cfg_path = args.targets or default_cfg
    cfg = yaml.safe_load(cfg_path.read_text())
    if (args.viewpoint_source == 'provisional-map' and
            str(cfg.get('status', '')).startswith('provisional') and not args.accept_provisional_base_poses):
        parser.error('基座系视点使用未复验历史手眼外参；预览前须显式传 --accept-provisional-base-poses')
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output/'session.json').write_text(json.dumps(dict(target_file=str(cfg_path), target_sha256=__import__('hashlib').sha256(cfg_path.read_bytes()).hexdigest(),
        status=cfg.get('status'), started_local=datetime.now().astimezone().isoformat(), execution='manual_RViz_MoveIt_only'), ensure_ascii=False, indent=2)+'\n')
    rclpy.init()
    app = Walkthrough(cfg, args.output)
    ids = sorted(map(int, cfg['markers']))
    sequence = [('home_start', None)] + [(f'id_{i}', i) for i in ids] + [('home_return', None)]
    if args.skip_home_start: sequence = sequence[1:]
    try:
        app.spin(1.0)
        print('流程只发布RViz预览目标；请人工在原生MoveIt面板Plan/Execute。到位并确认后输入 r 拍照记录，输入 s 跳过记录，q 退出。')
        for label, mid in sequence:
            if mid is None:
                app.publish_home()
                print(f'\n目标 {label}: 已发布已存档Home关节目标（rad）')
            else:
                try:
                    if args.viewpoint_source == 'plan-best-pose':
                        summary = app.plan_marker_view(mid)
                        print(f'\n目标 ID {mid}: plan_best_pose 候选已发布到 RViz 查询目标；{summary}')
                    else:
                        app.publish_marker_view(mid)
                        print(f'\n目标 ID {mid}: 已发布暂估基座码位姿生成的相机视点')
                except Exception as exc:
                    print(f'\n目标 ID {mid}: 候选未发布：{exc}')
                    try: answer = input('本目标不可规划；输入 s 跳过，q 退出: ').strip().lower()
                    except (EOFError, KeyboardInterrupt): break
                    if answer == 'q': break
                    continue
            try: answer = input('请在RViz手动Plan/Execute并确认到点；输入 r/s/q: ').strip().lower()
            except (EOFError, KeyboardInterrupt): break
            if answer == 'q': break
            if answer == 'r':
                try: app.capture(label, mid)
                except Exception as exc: print(f'记录失败（未改变机械臂）：{exc}')
            elif answer != 's':
                print('未记录；该目标结束。')
    finally:
        app.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__': main()
