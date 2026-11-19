#!/usr/bin/env python3
"""从手眼标定文件广播静态 TF（轻量、常驻）。

用途：不启动完整的 calib_node，也能让 `Link6 -> camera_link` 静态 TF 一直存在
（calibration.yaml 里存了 tf.matrix）。支持热重载：文件变化后自动重新广播。

**为什么不用 inspection_pkg.calibration**：那个模块 import 了 cv2，
而为了一条静态 TF 背上 cv2 实测要 132MB RSS（rclpy+tf2_ros+yaml 只要 40MB）。
本文件只做"读 yaml + 4x4 转四元数"，所以自带一个纯 Python 的转换函数，
行为与原实现逐位一致（改前后 TF 数值实测完全相同）。

参数：
  calibration_file  string 默认 ~/.config/inspection_pkg/calibration.yaml
  watch             bool   默认 true（监听文件变化自动重载）
  poll_period       double 默认 2.0 秒
"""
import math
import os

import rclpy
import yaml
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


def matrix_to_quaternion(m):
    """3x3 旋转矩阵（行优先的嵌套序列）-> (x, y, z, w)。

    与 calibration.matrix_to_quaternion 同一套分支算法，只是不依赖 numpy
    （矩阵只用到 [0..2][0..2]，所以传 4x4 也可以）。
    """
    tr = m[0][0] + m[1][1] + m[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        w, x = 0.25 * s, (m[2][1] - m[1][2]) / s
        y, z = (m[0][2] - m[2][0]) / s, (m[1][0] - m[0][1]) / s
    elif m[0][0] > m[1][1] and m[0][0] > m[2][2]:
        s = math.sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2
        w, x = (m[2][1] - m[1][2]) / s, 0.25 * s
        y, z = (m[0][1] + m[1][0]) / s, (m[0][2] + m[2][0]) / s
    elif m[1][1] > m[2][2]:
        s = math.sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2
        w, x = (m[0][2] - m[2][0]) / s, (m[0][1] + m[1][0]) / s
        y, z = 0.25 * s, (m[1][2] + m[2][1]) / s
    else:
        s = math.sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2
        w, x = (m[1][0] - m[0][1]) / s, (m[0][2] + m[2][0]) / s
        y, z = (m[1][2] + m[2][1]) / s, 0.25 * s
    return float(x), float(y), float(z), float(w)


def read_yaml(path, default=None):
    """等价于 calibration.load_yaml：文件不存在返回 default。"""
    if not os.path.exists(path):
        return default
    with open(path, 'r', encoding='utf-8') as f:
        return yaml.safe_load(f)


class TfFromCalibration(Node):
    def __init__(self):
        super().__init__('tf_from_calibration')
        default = os.path.join(os.path.expanduser('~'), '.config', 'inspection_pkg',
                               'calibration.yaml')
        self.declare_parameter('calibration_file', default)
        self.declare_parameter('watch', True)
        self.declare_parameter('poll_period', 2.0)
        self.path = self.get_parameter('calibration_file').value
        self.watch = self.get_parameter('watch').value
        self.broadcaster = StaticTransformBroadcaster(self)
        self._mtime = None
        self._load()
        if self.watch:
            self.create_timer(float(self.get_parameter('poll_period').value),
                              self._poll)

    def _load(self):
        data = read_yaml(self.path, {}) or {}
        tf = data.get('tf', {})
        m = tf.get('matrix')
        if not m:
            self.get_logger().warn(
                f'{self.path} 里没有 tf.matrix（还没做手眼标定？）')
            return
        ts = TransformStamped()
        ts.header.stamp = self.get_clock().now().to_msg()
        ts.header.frame_id = tf.get('parent', 'Link6')
        ts.child_frame_id = tf.get('child', 'camera_link')
        ts.transform.translation.x = float(m[0][3])
        ts.transform.translation.y = float(m[1][3])
        ts.transform.translation.z = float(m[2][3])
        x, y, z, w = matrix_to_quaternion(m)
        ts.transform.rotation.x = x
        ts.transform.rotation.y = y
        ts.transform.rotation.z = z
        ts.transform.rotation.w = w
        self.broadcaster.sendTransform(ts)
        self.get_logger().info(
            f'已广播静态TF {ts.header.frame_id}->{ts.child_frame_id} '
            f'平移[{m[0][3]:.4f} {m[1][3]:.4f} {m[2][3]:.4f}]m')

    def _poll(self):
        try:
            mt = os.path.getmtime(self.path)
        except OSError:
            return
        if self._mtime is None:
            self._mtime = mt
        elif mt != self._mtime:
            self._mtime = mt
            self.get_logger().info('标定文件已更新，重新广播 TF')
            self._load()


def main(args=None):
    rclpy.init(args=args)
    node = TfFromCalibration()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
