#!/usr/bin/env python3
"""在隔离仿真中核对统一模型、FK/碰撞接口，并可执行小角度往返。"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rcl_interfaces.srv import GetParameters
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import Constraints, JointConstraint, MotionPlanRequest, RobotState
from moveit_msgs.srv import GetMotionPlan, GetPositionFK, GetStateValidity
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts/reachability'))
from model import RM65Model, NAMES


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute-sim', action='store_true', help='仅通过仿真控制器执行关节1正2度并返回')
    parser.add_argument('--output', type=Path, default=ROOT/'records/model-unification-20261115/runtime.json')
    args = parser.parse_args()
    if os.environ.get('REALMAN_ENV_PROFILE') != 'simulation' or os.environ.get('ROS_DOMAIN_ID') != '86':
        raise RuntimeError('仅允许source scripts/source_sim_env.sh后的仿真域86')
    cfg = json.loads((ROOT/'config/reachability_rm65_controller_1p5m.json').read_text())
    model = RM65Model(cfg)
    rclpy.init()
    node = rclpy.create_node('verify_unified_model', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    feedback = {}
    sub = node.create_subscription(JointState, '/joint_states', lambda m: feedback.update(
        message=m, received=time.monotonic()), qos_profile_sensor_data)

    def until(condition, timeout=30):
        deadline = time.monotonic()+timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if condition():
                return
        raise TimeoutError('仿真接口等待超时')

    def call(name, typ, request):
        cli = node.create_client(typ, name)
        if not cli.wait_for_service(timeout_sec=30):
            raise RuntimeError(f'缺少服务: {name}')
        f = cli.call_async(request)
        until(f.done, 30)
        result = f.result()
        node.destroy_client(cli)
        return result

    def state(q):
        return RobotState(joint_state=JointState(name=NAMES, position=list(map(float, q))))

    def current():
        until(lambda: 'message' in feedback and time.monotonic()-feedback['received'] < 1.)
        m = feedback['message']
        return np.array([m.position[m.name.index(n)] for n in NAMES])

    report = dict(scope='隔离仿真；不连接机械臂，不启动厂商驱动', fk_checks=[], trajectories=[])
    try:
        if {'rm_driver', 'rm_control'} & set(node.get_node_names()):
            raise RuntimeError('当前域存在实机节点，拒绝验收')
        params = call('/move_group/get_parameters', GetParameters, GetParameters.Request(
            names=['robot_description', 'robot_description_semantic', 'use_sim_time'])).values
        baseline = (ROOT/cfg['urdf']).read_text()
        # MoveItConfigsBuilder可能经xacro去除注释；按模型元素校验，随后报告原文散列。
        def canonical(e):
            return e.tag, dict(e.attrib), (e.text or '').strip(), [canonical(c) for c in e]
        if canonical(ET.fromstring(params[0].string_value)) != canonical(ET.fromstring(baseline)):
            raise RuntimeError('运行中的MoveIt模型与固定基准不一致')
        if not params[2].bool_value:
            raise RuntimeError('运行中的MoveIt未使用仿真时钟')
        semantic = ET.parse(ROOT/cfg['srdf']).getroot()
        if canonical(ET.fromstring(params[1].string_value)) != canonical(semantic):
            raise RuntimeError('运行中的MoveIt语义与固定基准不一致')
        report['model_sha256'] = hashlib.sha256(baseline.encode()).hexdigest()
        home = current()
        rng = np.random.default_rng(6515)
        for q in [home, *[home+rng.uniform(-.02, .02, 6) for _ in range(12)]]:
            req = GetPositionFK.Request(robot_state=state(q), fk_link_names=['Link6'])
            req.header.frame_id = 'base_link'
            response = call('/compute_fk', GetPositionFK, req)
            if response.error_code.val != 1:
                raise RuntimeError('MoveIt FK失败')
            p = response.pose_stamped[0].pose
            expected = model.fk(q)
            position = np.array([p.position.x, p.position.y, p.position.z])
            rotation = Rotation.from_quat([p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
            pe = float(np.linalg.norm(position-expected[:3, 3]))
            ae = float((rotation.inv()*Rotation.from_matrix(expected[:3, :3])).magnitude())
            if pe > 1e-8 or ae > 1e-8:
                raise RuntimeError('离线FK和MoveIt FK不一致')
            valid = call('/check_state_validity', GetStateValidity,
                         GetStateValidity.Request(robot_state=state(q), group_name='rm_group')).valid
            offline = bool(model.valid(q))
            if valid != offline:
                raise RuntimeError('当前测试构型的完整附件碰撞判定不一致')
            report['fk_checks'].append(dict(position_error_m=pe, rotation_error_rad=ae,
                                           moveit_valid=valid, offline_valid=offline))
        # 从独立随机构型中寻找“裸臂清楚、附件碰撞”的反例，防止附件被静默忽略。
        for _ in range(1000):
            collision_q = rng.uniform(*model.limits.T)
            if model.collision_mask(collision_q) == 1 << 15:
                response = call('/check_state_validity', GetStateValidity,
                    GetStateValidity.Request(robot_state=state(collision_q), group_name='rm_group'))
                if response.valid:
                    raise RuntimeError('附件碰撞反例未被MoveIt检出')
                report['attachment_collision_case'] = dict(q=collision_q.tolist(),
                    offline_mask=1 << 15, moveit_valid=False,
                    contacts=[[c.contact_body_1, c.contact_body_2] for c in response.contacts])
                break
        else:
            raise RuntimeError('未得到附件碰撞反例')
        controller = ActionClient(node, ExecuteTrajectory, '/execute_trajectory')
        for label, goal in [('joint1_plus_2deg', home+np.deg2rad([2., 0, 0, 0, 0, 0])), ('return', home)]:
            q = current()
            request = MotionPlanRequest(group_name='rm_group', start_state=state(q),
                planner_id='RRTConnectkConfigDefault', num_planning_attempts=1, allowed_planning_time=3.,
                max_velocity_scaling_factor=.15, max_acceleration_scaling_factor=.15,
                goal_constraints=[Constraints(joint_constraints=[JointConstraint(
                    joint_name=n, position=float(v), tolerance_above=.001, tolerance_below=.001, weight=1.)
                    for n, v in zip(NAMES, goal)])])
            started = time.monotonic()
            response = call('/plan_kinematic_path', GetMotionPlan,
                GetMotionPlan.Request(motion_plan_request=request)).motion_plan_response
            if response.error_code.val != 1 or not response.trajectory.joint_trajectory.points:
                raise RuntimeError('仿真规划失败')
            row = dict(phase=label, planning_wall_s=time.monotonic()-started,
                       points=len(response.trajectory.joint_trajectory.points), executed=False)
            if args.execute_sim:
                if not controller.wait_for_server(timeout_sec=10):
                    raise RuntimeError('缺少仿真轨迹执行Action')
                started = time.monotonic()
                f = controller.send_goal_async(ExecuteTrajectory.Goal(trajectory=response.trajectory))
                until(f.done, 10)
                if not f.result().accepted:
                    raise RuntimeError('仿真轨迹被拒绝')
                done = f.result().get_result_async()
                until(done.done, 30)
                if done.result().result.error_code.val != 1:
                    raise RuntimeError('仿真轨迹执行失败')
                until(lambda: np.max(np.abs(current()-goal)) < .01, 10)
                row.update(executed=True, execution_wall_s=time.monotonic()-started,
                           final_max_error_deg=float(np.rad2deg(np.max(np.abs(current()-goal)))))
            report['trajectories'].append(row)
        report['passed'] = True
    finally:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
        node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
