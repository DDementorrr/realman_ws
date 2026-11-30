#!/usr/bin/env python3
"""Bounded joint1 MoveIt probe. Motion requires explicit --execute."""
import argparse, json, math, time
import os
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from moveit_msgs.msg import Constraints, JointConstraint
from moveit_msgs.srv import GetMotionPlan
from moveit_msgs.action import ExecuteTrajectory
from rclpy.action import ActionClient
from std_msgs.msg import Empty
from rm_ros_interfaces.msg import Jointerrorcode, Jointenflag
from rosidl_runtime_py.convert import message_to_ordereddict


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--execute', action='store_true')
    p.add_argument('--offset-deg', type=float, default=-2.)
    p.add_argument('--output', type=Path, required=True)
    a=p.parse_args()
    if a.execute and (os.environ.get('REALMAN_ENV_PROFILE')!='hardware' or os.environ.get('ROS_DOMAIN_ID')!='43'):
        p.error('execution requires explicit hardware profile in site domain 43')
    if not 0 < abs(a.offset_deg) <= 5: p.error('offset must be nonzero and <=5 degrees')
    a.output.mkdir(parents=True, exist_ok=False)
    rclpy.init(); n=rclpy.create_node('moveit_hardware_small_move')
    latest=[]; history=[]
    health={}; in_flight=False; handle=None
    stop=n.create_publisher(Empty,'/rm_driver/move_stop_cmd',10)
    n.create_subscription(Jointerrorcode,'/rm_driver/udp_joint_error_code',lambda m:health.update(error=(time.monotonic(),list(m.joint_error))),10)
    n.create_subscription(Jointenflag,'/rm_driver/udp_joint_en_flag',lambda m:health.update(enable=(time.monotonic(),list(m.joint_en_flag))),10)
    def cb(m):
        latest[:]=[(time.monotonic(),m)]
        history.append(dict(received_s=time.time(),state=message_to_ordereddict(m)))
    n.create_subscription(JointState,'/joint_states',cb,qos_profile_sensor_data)
    def spin_until(predicate, timeout):
        end=time.monotonic()+timeout
        while not predicate():
            if time.monotonic()>end: raise RuntimeError('timeout waiting for feedback/result')
            rclpy.spin_once(n,timeout_sec=.02)
    def result(f,timeout=20):
        spin_until(f.done,timeout); return f.result()
    report={'executed':False,'offset_deg':a.offset_deg,'velocity_scale':.05,'acceleration_scale':.05}
    try:
        spin_until(lambda: bool(latest),5)
        current=latest[0][1]; q=dict(zip(current.name,current.position))
        names=[f'joint{i}' for i in range(1,7)]
        if not all(x in q and math.isfinite(q[x]) for x in names): raise RuntimeError('incomplete arm feedback')
        if abs(n.get_clock().now().nanoseconds*1e-9-(current.header.stamp.sec+current.header.stamp.nanosec*1e-9))>1: raise RuntimeError('stale source joint timestamp')
        target=[q[x] for x in names]; target[0]+=math.radians(a.offset_deg)
        report.update(start_rad=[q[x] for x in names],target_rad=target,observed_joint_names=current.name)
        cli=n.create_client(GetMotionPlan,'/plan_kinematic_path')
        if not cli.wait_for_service(timeout_sec=10): raise RuntimeError('MoveIt planning service missing')
        req=GetMotionPlan.Request(); m=req.motion_plan_request
        m.group_name='rm_group';m.pipeline_id='ompl';m.planner_id='RRTConnectkConfigDefault'
        m.allowed_planning_time=5.;m.num_planning_attempts=1
        m.max_velocity_scaling_factor=.05;m.max_acceleration_scaling_factor=.05
        m.start_state.joint_state=current;m.start_state.is_diff=True
        goal=Constraints()
        goal.joint_constraints=[JointConstraint(joint_name=name,position=v,tolerance_above=.0005,tolerance_below=.0005,weight=1.) for name,v in zip(names,target)]
        m.goal_constraints=[goal]
        response=result(cli.call_async(req)).motion_plan_response
        report['planning_response']=message_to_ordereddict(response)
        if response.error_code.val!=1: raise RuntimeError(f'planning failed: {response.error_code.val}')
        traj=response.trajectory.joint_trajectory
        if list(traj.joint_names)!=names or len(traj.points)<4: raise RuntimeError('unsupported official adapter joint order / fewer than 4 points')
        for pt in traj.points:
            if len(pt.positions)!=6 or not all(math.isfinite(v) and abs(v-q[name])<=math.radians(6) for name,v in zip(names,pt.positions)):
                raise RuntimeError('planned trajectory outside small-move scope')
            if len(pt.velocities)!=6 or len(pt.accelerations)!=6:
                raise RuntimeError('official adapter requires six velocities/accelerations')
        report['planned_points']=len(traj.points)
        report['trajectory_duration_s']=traj.points[-1].time_from_start.sec+traj.points[-1].time_from_start.nanosec*1e-9
        if a.execute:
            spin_until(lambda:all(k in health for k in ('error','enable')),3)
            if any(time.monotonic()-health[k][0]>1 for k in ('error','enable')) or any(health['error'][1]) or len(health['enable'][1])!=6 or not all(health['enable'][1]):
                raise RuntimeError('joint error/enable feedback not ready')
            live=dict(zip(latest[0][1].name,latest[0][1].position))
            if time.monotonic()-latest[0][0]>.5 or any(abs(live[x]-q[x])>math.radians(.3) for x in names):
                raise RuntimeError('start changed or stale: replan required')
            action=ActionClient(n,ExecuteTrajectory,'/execute_trajectory')
            if not action.wait_for_server(timeout_sec=5): raise RuntimeError('execute action missing')
            in_flight=True
            handle=result(action.send_goal_async(ExecuteTrajectory.Goal(trajectory=response.trajectory)),5)
            if not handle.accepted:
                in_flight=False
                raise RuntimeError('MoveIt rejected execution')
            report['executed']=True
            pending=handle.get_result_async(); deadline=time.monotonic()+max(15,report['trajectory_duration_s']+10)
            while not pending.done():
                rclpy.spin_once(n,timeout_sec=.01)
                if time.monotonic()>deadline or time.monotonic()-latest[0][0]>.5 or time.monotonic()-health['error'][0]>1 or any(health['error'][1]):
                    raise RuntimeError('execution timeout / lost feedback / joint error')
            completed=pending.result();report['execution_result']=message_to_ordereddict(completed)
            if completed.result.error_code.val!=1: raise RuntimeError('MoveIt execution failed')
            spin_until(lambda:all(abs(dict(zip(latest[0][1].name,latest[0][1].position))[x]-v)<math.radians(.3) for x,v in zip(names,target)),5)
            report['feedback_at_target']=True
            report['final_rad']=list(latest[0][1].position)
            in_flight=False
    except (Exception, KeyboardInterrupt) as exc:
        report['error']=str(exc)
        if in_flight:
            stop.publish(Empty())
            if handle is not None and handle.accepted: handle.cancel_goal_async()
            report['stop_requested']=True
            # Best effort request; physical stop must still be checked at the arm.
            for _ in range(10): rclpy.spin_once(n,timeout_sec=.02)
    finally:
        (a.output/'report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2)+'\n')
        (a.output/'feedback.json').write_text(json.dumps(history)+'\n')
        print(json.dumps({k:v for k,v in report.items() if k!='planning_response'},ensure_ascii=False,indent=2))
        n.destroy_node();rclpy.shutdown()
    return 1 if 'error' in report else 0
if __name__=='__main__': raise SystemExit(main())
