#!/usr/bin/env python3
"""Verify the isolated visual-box simulation, including a small planned motion.

Refuses hardware domains/profile and checks Gazebo feedback before sending goals.
No pick/place scene or task is loaded.
"""
import argparse
import json
import math
import os
from pathlib import Path
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo, JointState
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.msg import Constraints, JointConstraint
from rcl_interfaces.srv import GetParameters
from tf2_ros import Buffer, TransformListener


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path('records/workspace-merge-20261112/visual-box-runtime.json'))
    args = parser.parse_args()
    assert os.environ.get('REALMAN_ENV_PROFILE') == 'simulation'
    assert os.environ.get('ROS_DOMAIN_ID') not in {'42', '43'}
    rclpy.init()
    node = Node('verify_visual_box_runtime', parameter_overrides=[rclpy.parameter.Parameter('use_sim_time', value=True)])
    received = {'color': [], 'depth': [], 'info': [], 'joints': []}
    topics = [('color', Image, '/camera/color/image_raw'), ('depth', Image, '/camera/depth/image_rect_raw'),
              ('info', CameraInfo, '/camera/color/camera_info'), ('joints', JointState, '/joint_states')]
    def store(key, msg):
        received[key].append(msg)
        received[key] = received[key][-120:]
    subscriptions = [node.create_subscription(typ, topic, lambda msg, key=key: store(key, msg), qos_profile_sensor_data)
                     for key, typ, topic in topics]
    tf = Buffer(); listener = TransformListener(tf, node)
    def until(condition, seconds=30):
        end = time.monotonic()+seconds
        while not condition() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        assert condition(), 'timed out waiting for simulation data/result'
    def await_future(future, seconds=30):
        until(future.done, seconds)
        return future.result()
    until(lambda: all(len(received[key]) >= 10 for key in received), 90)
    until(lambda: {'deployed_sim_bridge', 'gazebo_description_publisher', 'move_group'} <= set(node.get_node_names()))
    names = node.get_node_names()
    assert not any(name.startswith('pick_place') or name in {'rm_driver', 'rm_control', 'task_node'} for name in names), names
    assert 'deployed_sim_bridge' in names and 'gazebo_description_publisher' in names
    client = node.create_client(GetParameters, '/gazebo_description_publisher/get_parameters')
    assert client.wait_for_service(timeout_sec=10)
    response = await_future(client.call_async(GetParameters.Request(names=['robot_description'])))
    xml = ET.fromstring(response.values[0].string_value)
    origin = xml.find("joint[@name='joint6']/origin")
    assert abs(float(origin.get('xyz').split()[1])+.1668000072) < 1e-10
    assert xml.find("link[@name='camera_link']") is not None
    assert xml.find("link[@name='ctag2f120_base_link']") is not None
    until(lambda: tf.can_transform('base_link', 'camera_color_optical_frame', rclpy.time.Time()))
    transform = tf.lookup_transform('base_link', 'camera_color_optical_frame', rclpy.time.Time())
    color, depth, info = [received[key][-1] for key in ('color', 'depth', 'info')]
    assert color.encoding in {'rgb8', 'bgr8'} and depth.encoding == '32FC1', (color.encoding, depth.encoding)
    pixels = np.frombuffer(bytes(color.data), np.uint8).reshape(color.height, color.step)[:, :color.width*3].reshape(color.height, color.width, 3)
    if color.encoding == 'bgr8': pixels = pixels[:, :, ::-1]
    red = (pixels[:,:,0] > 90) & (pixels[:,:,0] > pixels[:,:,1]*1.8) & (pixels[:,:,0] > pixels[:,:,2]*1.8)
    depths = np.frombuffer(bytes(depth.data), dtype='<f4').reshape(depth.height, depth.step//4)[:, :depth.width]
    assert red.sum() > 100, f'colored box not visible: {red.sum()} pixels'
    visible_depth = depths[red]
    visible_depth = visible_depth[np.isfinite(visible_depth) & (visible_depth > 0)]
    assert len(visible_depth) > 100 and .4 < float(np.median(visible_depth)) < .9
    assert info.width == 640 and info.height == 480 and abs(info.k[0]-385.7960205078125) < .1
    assert color.header.frame_id == 'camera_color_optical_frame'
    # Save actual rendered RGB/depth evidence without inventing detections.
    import cv2
    args.output.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(args.output.with_name('visual-box-color.png')), pixels[:,:,::-1])
    np.save(args.output.with_name('visual-box-depth.npy'), depths)
    joints = dict(zip(received['joints'][-1].name, received['joints'][-1].position))
    assert all(f'joint{i}' in joints for i in range(1,7))
    assert all(j.get('type') == 'fixed' for j in xml.findall('joint') if j.get('name', '').startswith('ctag2f120_'))
    # Plan and execute a small arm motion using native MoveIt and Gazebo feedback.
    plan_client = node.create_client(GetMotionPlan, '/plan_kinematic_path')
    assert plan_client.wait_for_service(timeout_sec=15)
    def plan_and_execute(offset):
        current = received['joints'][-1]
        q = dict(zip(current.name, current.position))
        req = GetMotionPlan.Request(); request = req.motion_plan_request
        request.group_name = 'rm_group'; request.pipeline_id = 'ompl'; request.planner_id = 'RRTConnectkConfigDefault'
        request.allowed_planning_time = 8.; request.num_planning_attempts = 3
        request.max_velocity_scaling_factor = .1; request.max_acceleration_scaling_factor = .1
        request.start_state.joint_state = current
        goal = Constraints()
        for i in range(1,7):
            name = f'joint{i}'; target = joints[name]+offset if i == 1 else joints[name]
            goal.joint_constraints.append(JointConstraint(joint_name=name, position=target,
                                                        tolerance_above=.002, tolerance_below=.002, weight=1.))
        request.goal_constraints = [goal]
        result = await_future(plan_client.call_async(req), 30).motion_plan_response
        assert result.error_code.val == 1, f'MoveIt planning failed: {result.error_code.val}'
        action = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        assert action.wait_for_server(timeout_sec=10)
        handle = await_future(action.send_goal_async(ExecuteTrajectory.Goal(trajectory=result.trajectory)))
        assert handle.accepted
        completed = await_future(handle.get_result_async(), 40)
        assert completed.result.error_code.val == 1, completed.result.error_code.val
        until(lambda: abs(dict(zip(received['joints'][-1].name, received['joints'][-1].position))['joint1']-(joints['joint1']+offset)) < .015)
        return len(result.trajectory.joint_trajectory.points)
    points = plan_and_execute(.03)
    plan_and_execute(0.)
    output = dict(passed=True, node_names=sorted(names), controller_d6_m=.1668000072,
                  color_encoding=color.encoding, depth_encoding=depth.encoding, resolution=[info.width,info.height],
                  color_fx=info.k[0], red_box_pixels=int(red.sum()), box_depth_m=float(np.median(visible_depth)),
                  arm_planned_points=points, arm_planning_execution_return=True, gripper_fixed_geometry=True,
                  scope='Isolated simple visual-box simulation only; no pick/place or hardware execution')
    args.output.write_text(json.dumps(output, indent=2)+'\n')
    print(json.dumps(output, indent=2))
    node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
