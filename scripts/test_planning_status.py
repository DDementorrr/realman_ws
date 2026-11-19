#!/usr/bin/env python3
"""Observe an actual planner's no-input failure; no controller or simulator."""
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
import yaml


def main():
    executable, fixture = sys.argv[1], Path(sys.argv[2])
    rclpy.init(args=[])
    node = rclpy.create_node('planning_status_probe')
    statuses, ready = [], []
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/pick_place/planning_status',
                             lambda msg: statuses.append(yaml.safe_load(msg.data)), qos)
    node.create_subscription(Bool, '/pick_place/plan_ready', lambda msg: ready.append(msg.data), qos)
    with tempfile.TemporaryDirectory(prefix='planning-status-') as temporary:
        env = os.environ.copy()
        env['ROS_LOG_DIR'] = temporary
        with open(Path(temporary) / 'planner.log', 'w+') as output:
            process = subprocess.Popen([
                executable, '--ros-args', '--params-file', str(fixture / 'planning.yaml'),
                '--params-file', str(fixture / 'task.yaml'), '-p', 'use_sim_time:=false',
                '-p', 'input_wait_timeout_sec:=3.0'], env=env, stdout=output, stderr=output)
            try:
                deadline = time.monotonic() + 12.0
                while time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if process.poll() is not None and statuses and statuses[-1]['state'] == 'failed':
                        break
                output.seek(0)
                log = output.read()
                assert process.poll() == 1, log
                assert any(s['state'] == 'waiting' for s in statuses), (statuses, log)
                assert statuses[-1]['state'] == 'failed', (statuses, log)
                assert 'Timed out waiting' in statuses[-1]['detail'], statuses
                assert not any(ready), ready
                print('PASS actual planner delivers waiting/failure reason and never signals plan-ready')
            finally:
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=5)
                node.destroy_node()
                rclpy.shutdown()


def persistent_retry():
    executable, fixture = sys.argv[1], Path(sys.argv[2])
    rclpy.init(args=[])
    node = rclpy.create_node('persistent_planner_probe')
    statuses = []
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, '/pick_place/planning_status',
                             lambda msg: statuses.append(yaml.safe_load(msg.data)), qos)
    client = node.create_client(Trigger, '/pick_place/plan')

    def wait(predicate, timeout=10):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if predicate():
                return
        raise AssertionError('persistent planner probe timed out')

    with tempfile.TemporaryDirectory(prefix='persistent-planner-') as temporary:
        with open(Path(temporary) / 'planner.log', 'w+') as output:
            process = subprocess.Popen([
                executable, '--ros-args', '--params-file', str(fixture / 'planning.yaml'),
                '--params-file', str(fixture / 'task.yaml'), '-p', 'use_sim_time:=false',
                '-p', 'input_wait_timeout_sec:=1.0', '-p', 'keep_alive:=true'],
                stdout=output, stderr=output)
            try:
                wait(lambda: statuses and statuses[-1]['state'] == 'failed')
                assert process.poll() is None, 'interactive planner exited after failure'
                assert client.wait_for_service(timeout_sec=3)
                statuses.clear()
                # A received failure can precede the publisher's bounded DDS
                # acknowledgement wait and release of the planning mutex.
                for _ in range(50):
                    retry = client.call_async(Trigger.Request())
                    wait(lambda: retry.done() or (statuses and statuses[-1]['state'] == 'waiting'))
                    if not retry.done():
                        break
                    assert 'already running' in retry.result().message, retry.result()
                    rclpy.spin_once(node, timeout_sec=.05)
                else:
                    raise AssertionError('planner never released initial failed attempt')
                duplicate = client.call_async(Trigger.Request())
                wait(duplicate.done)
                assert not duplicate.result().success and 'already running' in duplicate.result().message
                wait(retry.done)
                assert not retry.result().success and process.poll() is None
                assert any(s['state'] == 'failed' for s in statuses)
                print('PASS actual MTC planner survives failed attempts, accepts retry and rejects concurrent requests')
            finally:
                if process.poll() is None:
                    process.terminate()
                    process.wait(timeout=8)
                node.destroy_node()
                rclpy.shutdown()


if __name__ == '__main__':
    main()
    persistent_retry()
