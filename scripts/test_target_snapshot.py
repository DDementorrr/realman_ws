#!/usr/bin/env python3
"""Real ArUco decoding/TF and capture service; synthetic RGB-D, no simulator."""
import copy
import tempfile
import threading
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, TransformStamped
from moveit_msgs.msg import CollisionObject
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from std_msgs.msg import Bool
from tf2_ros import Buffer
import yaml

from pick_place_perception.aruco_object_pose import ArucoObjectPose
from test_perception_config import VALID


def run():
    with tempfile.TemporaryDirectory() as directory:
        params = dict(VALID, snapshot_mode=True, target_max_age_sec=0.3)
        path = Path(directory) / 'params.yaml'
        path.write_text(yaml.safe_dump({'aruco_object_pose': {'ros__parameters': params}}))
        rclpy.init(args=['--ros-args', '--params-file', str(path)])
        perception, observer = ArucoObjectPose(), Node('target_snapshot_probe')
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        poses, objects, live, visibility = [], [], [], []
        observer.create_subscription(PoseStamped, '/object_pose', poses.append, qos)
        observer.create_subscription(CollisionObject, '/perception/collision_objects', objects.append, qos)
        observer.create_subscription(PoseStamped, '/perception/object_pose_live', live.append, 10)
        observer.create_subscription(Bool, '/perception/target_visible', lambda p: visibility.append(p.data), 10)
        capture = observer.create_client(Trigger, '/perception/capture_target')
        executor = MultiThreadedExecutor(num_threads=3)
        executor.add_node(perception)
        executor.add_node(observer)
        spin = threading.Thread(target=executor.spin)
        spin.start()

        def wait(predicate, timeout=5):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                if predicate():
                    return
                time.sleep(.01)
            raise AssertionError('snapshot probe timed out')

        def request():
            future = capture.call_async(Trigger.Request())
            wait(future.done)
            return future.result()

        try:
            assert capture.wait_for_service(timeout_sec=5)
            wait(lambda: perception.pose_pub.get_subscription_count() > 0)
            assert not request().success
            transform = TransformStamped()
            transform.header.frame_id = VALID['output_frame']
            transform.child_frame_id = VALID['camera_frame']
            transform.transform.rotation.w = 1.
            perception.tf_buffer.set_transform_static(transform, 'test')
            info = CameraInfo()
            info.k = [200., 0., 99.5, 0., 200., 99.5, 0., 0., 1.]
            perception.info = info
            gray = np.full((200, 200), 255, dtype=np.uint8)
            gray[50:150, 50:150] = cv2.aruco.drawMarker(perception.dictionary, 1, 100)
            rgb = Image(height=200, width=200, encoding='rgb8', step=600,
                        data=np.repeat(gray[:, :, None], 3, axis=2).tobytes())
            depth = Image(height=200, width=200, encoding='32FC1', step=800,
                          data=np.full((200, 200), .5, dtype='<f4').tobytes())

            def frame():
                rgb.header.stamp = depth.header.stamp = perception.get_clock().now().to_msg()
                before = len(visibility)
                perception.on_image(copy.deepcopy(rgb))
                perception.on_depth(copy.deepcopy(depth))
                wait(lambda: len(visibility) > before)

            frame()
            wait(lambda: bool(live))
            wait(lambda: visibility and visibility[-1])
            assert not poses and not objects, 'continuous frames must not write task scene'
            assert request().success
            wait(lambda: len(poses) == len(objects) == 1)
            first = copy.deepcopy(poses[0])
            transform.transform.translation.x = .03
            perception.tf_buffer.set_transform_static(transform, 'test')
            for _ in range(5):
                frame()
            wait(lambda: len(live) >= 6)
            assert len(poses) == len(objects) == 1, 'task snapshot changed without capture'
            assert request().success
            wait(lambda: len(poses) == len(objects) == 2)
            assert abs(poses[-1].pose.position.x - first.pose.position.x - .03) < 1e-6
            time.sleep(.35)
            assert not request().success, 'stale image reused'
            frame()
            wait(lambda: len(live) >= 7)
            live_count = len(live)
            blank = copy.deepcopy(rgb)
            blank.data = bytes([255]) * len(rgb.data)
            blank.header.stamp = perception.get_clock().now().to_msg()
            blank_depth = copy.deepcopy(depth)
            blank_depth.header.stamp = blank.header.stamp
            perception.on_image(blank)
            perception.on_depth(blank_depth)
            wait(lambda: visibility and not visibility[-1])
            assert len(live) == live_count, 'lost recognition published a live pose'
            assert not request().success, 'lost recognition reused'
            assert len(poses) == len(objects) == 2
            # RGB first, depth and image-time TF later: no false frame while
            # waiting, and processing uses the matching frame, not old depth.
            before = len(live)
            delayed = copy.deepcopy(rgb)
            delayed.header.stamp = perception.get_clock().now().to_msg()
            delayed_depth = copy.deepcopy(depth)
            delayed_depth.header.stamp = delayed.header.stamp
            perception.on_image(delayed)
            time.sleep(.06)
            assert len(live) == before
            perception.on_depth(delayed_depth)
            wait(lambda: len(live) == before+1)
            assert live[-1].header.stamp == delayed.header.stamp
            assert request().success
            perception.tf_buffer = Buffer()
            before = len(live)
            delayed.header.stamp = perception.get_clock().now().to_msg()
            delayed_depth.header.stamp = delayed.header.stamp
            perception.on_image(copy.deepcopy(delayed))
            perception.on_depth(copy.deepcopy(delayed_depth))
            time.sleep(.06)
            assert len(live) == before, 'frame processed before its TF arrived'
            perception.tf_buffer.set_transform_static(transform, 'delayed-test')
            wait(lambda: len(live) == before+1)
            assert live[-1].header.stamp == delayed.header.stamp
            assert request().success
            print('PASS delayed matching depth is paired by timestamp without invalidating the RGB frame')
            print('PASS delayed image-time TF is awaited without blocking image/depth subscriptions')
            print('PASS capture uses new image-time camera TF; continuous frames keep task snapshot stable')
            print('PASS missing, stale and lost-recognition captures publish no task input')
        finally:
            executor.shutdown()
            spin.join(timeout=3)
            perception.destroy_node()
            observer.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    run()
