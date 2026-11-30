#!/usr/bin/env python3
"""只读检查当前F120固定巡检几何；不声明夹爪执行能力，不发送目标。"""
import argparse
import os
import time
import xml.etree.ElementTree as ET
import rclpy
from rcl_interfaces.srv import GetParameters
from sensor_msgs.msg import JointState
from rclpy.qos import qos_profile_sensor_data


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gripper-model', choices=['ctag2f120'], default='ctag2f120')
    parser.add_argument('--timeout', type=float, default=10.)
    args = parser.parse_args()
    if os.environ.get('REALMAN_ENV_PROFILE') != 'simulation':
        raise RuntimeError('请先加载仿真环境')
    rclpy.init()
    node = rclpy.create_node('verify_fixed_f120')
    messages = []
    sub = node.create_subscription(JointState, '/joint_states', messages.append, qos_profile_sensor_data)
    try:
        client = node.create_client(GetParameters, '/move_group/get_parameters')
        if not client.wait_for_service(timeout_sec=args.timeout):
            raise RuntimeError('MoveIt未启动')
        future = client.call_async(GetParameters.Request(names=['robot_description', 'use_sim_time']))
        rclpy.spin_until_future_complete(node, future, timeout_sec=args.timeout)
        if not future.done():
            raise TimeoutError('模型参数读取超时')
        values = future.result().values
        assert values[1].bool_value, '必须使用仿真时钟'
        model = ET.fromstring(values[0].string_value)
        joints = [j for j in model.findall('joint') if j.get('name', '').startswith('ctag2f120_')]
        assert joints and all(j.get('type') == 'fixed' for j in joints)
        assert 'ctm2f110' not in values[0].string_value.lower()
        deadline = time.monotonic()+args.timeout
        while not messages and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        assert messages and set(f'joint{i}' for i in range(1, 7)) <= set(messages[-1].name)
        print(f'PASS F120固定几何{len(joints)}个关节、相机/机械臂反馈模型；不验收夹爪开合或抓放')
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
