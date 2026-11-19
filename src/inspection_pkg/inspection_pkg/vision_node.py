#!/usr/bin/env python3
"""相机拍照 + 识别节点 (vision_node)

职责：
- 订阅 realsense2_camera 发布的彩色图话题，缓存最新一帧
- 提供 /inspection/vision/capture (std_srvs/Trigger)：取当前帧识别，结果写回 message

参数：
  camera_topic   string 默认 '/camera/color/image_raw'（D455 realsense 默认命名）
  camera_info_topic string 默认 '/camera/color/camera_info'
  target_type    string 默认 'none'：none=占位；chessboard=棋盘格；aruco=ArUco 码
  board_cols/board_rows/square_size  棋盘格参数
  aruco_dict/aruco_id/aruco_len      ArUco 参数

★ 相机话题名以实际为准（D455 插上后）：
    ros2 topic list | grep -i image
"""
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo
from std_srvs.srv import Trigger
from cv_bridge import CvBridge

from inspection_pkg import targets

DEFAULT_CAMERA_TOPIC = '/camera/color/image_raw'


class VisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')
        self.declare_parameter('camera_topic', DEFAULT_CAMERA_TOPIC)
        self.declare_parameter('camera_info_topic', '/camera/color/camera_info')
        self.declare_parameter('target_type', 'none')
        self.declare_parameter('board_cols', 6)
        self.declare_parameter('board_rows', 4)
        self.declare_parameter('square_size', 0.030)
        self.declare_parameter('aruco_dict', 'DICT_4X4_50')
        self.declare_parameter('aruco_id', 0)
        self.declare_parameter('aruco_len', 0.05)
        gp = self.get_parameter
        self.camera_topic = gp('camera_topic').value
        self.target_type = gp('target_type').value
        self.board = (int(gp('board_cols').value), int(gp('board_rows').value),
                      float(gp('square_size').value))
        self.aruco = (gp('aruco_dict').value, int(gp('aruco_id').value),
                      float(gp('aruco_len').value))
        self.bridge = CvBridge()
        self.K = None
        self.D = None
        self.latest = None
        self.sub = self.create_subscription(Image, self.camera_topic, self.on_image, 10)
        self.create_subscription(CameraInfo, gp('camera_info_topic').value,
                                 self.on_info, 10)
        self.srv = self.create_service(Trigger, '/inspection/vision/capture',
                                       self.on_capture)
        self.get_logger().info(
            f'vision_node 就绪，订阅 {self.camera_topic}，目标类型 {self.target_type}')

    def on_info(self, msg):
        self.K = np.array(msg.k, float).reshape(3, 3)
        self.D = np.array(msg.d, float)

    def on_image(self, msg):
        self.latest = msg

    def on_capture(self, req, resp):
        if self.latest is None:
            resp.success = False
            resp.message = '尚无图像（相机未启动或无数据）'
            return resp
        ok, msg = self.recognize(self.latest)
        resp.success = ok
        resp.message = msg
        return resp

    def recognize(self, img_msg):
        if self.target_type == 'none' or self.K is None:
            return True, f'OK(占位识别 {img_msg.width}x{img_msg.height})'
        img = self.bridge.imgmsg_to_cv2(img_msg, desired_encoding='bgr8')
        info = targets.detect(img, self.K, self.D, self.target_type,
                              self.board, self.aruco)
        if info is None:
            return False, f'未检测到目标({self.target_type})'
        u, v = info['uv']
        Z = float(info['p_cam'][2])
        idtxt = f" ID{info['id']}" if info.get('id') is not None else ''
        return True, (f"检测到{self.target_type}{idtxt} 像素({u:.1f},{v:.1f}) "
                      f"深度{Z:.3f}m 重投影{info['reproj']:.2f}px")


def main(args=None):
    rclpy.init(args=args)
    node = VisionNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
