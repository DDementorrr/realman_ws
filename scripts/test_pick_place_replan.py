#!/usr/bin/env python3
"""Production replan interlock with real ROS services and a MOCK planner."""
import sys
import tempfile
import threading
from pathlib import Path

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from test_ros_action_backend_rclpy import wait_until

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/ros2_adapters/pick_place_sim/scripts'))
from execute_pick_place import PickPlaceExecution


def run():
    with tempfile.TemporaryDirectory() as directory:
        rclpy.init(args=['--ros-args', '-p', f'execution_fault_latch_file:={directory}/fault.json'])
        execution, planner, observer = PickPlaceExecution(), Node('mock_planner'), Node('replan_probe')
        release, entered = threading.Event(), threading.Event()
        calls = []

        def plan(_, response):
            calls.append(1)
            entered.set()
            release.wait(5)
            response.success = False
            response.message = 'fixture: unreachable new start'
            return response

        planner.create_service(Trigger, '/pick_place/plan', plan)
        client = observer.create_client(Trigger, '/pick_place/replan')
        executor = MultiThreadedExecutor(num_threads=6)
        for node in (execution, planner, observer):
            executor.add_node(node)
        spin = threading.Thread(target=executor.spin)
        spin.start()
        try:
            assert client.wait_for_service(timeout_sec=5)
            wait_until(execution.plan_client.service_is_ready, 5, 'mock planner')
            execution.sim_state = 'detached'
            execution.busy = True
            assert not execution.replan(None, Trigger.Response()).success
            execution.busy = False
            execution.execution_fault = 'unconfirmed stop'
            assert not execution.replan(None, Trigger.Response()).success
            execution.execution_fault = None
            execution.sim_state = 'attached'
            assert not execution.replan(None, Trigger.Response()).success
            execution.sim_state = 'detached'
            assert not calls
            execution.candidate_report = {'old': 'candidate'}
            future = client.call_async(Trigger.Request())
            assert entered.wait(3)
            assert execution.replanning and execution.candidate_report is None
            assert execution.started_automatically, "explicit replan must suppress auto execution"
            assert not execution.trigger(None, Trigger.Response()).success
            assert not execution.reset(None, Trigger.Response()).success
            assert not execution.replan(None, Trigger.Response()).success
            release.set()
            wait_until(future.done, 3, 'failed replan result')
            assert not future.result().success and 'unreachable' in future.result().message
            assert not execution.replanning and execution.candidate_report is None
            assert not execution.ready() and len(calls) == 1
            # Late data from an older topic must not reopen a failed attempt.
            execution.candidate_report = {'selected_id': 'old'}
            assert 'planner_failed' in execution.readiness_detail()
            assert not execution.ready()
            entered.clear()
            second = client.call_async(Trigger.Request())
            wait_until(second.done, 3, 'retry after failure')
            assert len(calls) == 2 and not second.result().success
            print('PASS execution/reset/concurrent replan blocked; failed replan invalidates old candidate and permits retry')
            print('PASS running task, attached object and latched fault reject replan before dispatch')
        finally:
            release.set()
            executor.shutdown()
            spin.join(timeout=3)
            for node in (execution, planner, observer):
                node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    run()
