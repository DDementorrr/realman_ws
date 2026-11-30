#!/usr/bin/env python3
"""Bounded site-authorized single-joint MoveJ acceptance, dry-run by default.

Never enables/powers the arm. The official driver performs MoveJ. Abort sends
one stop and does not automatically attempt a return. This is supervised small
motion acceptance, NOT a substitute for full tool/environment path planning.
"""
import argparse
import json
import math
import sys
import socket
import time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Empty
from rm_ros_interfaces.msg import Movej, Jointenflag, Jointerrorcode


class PersistentTCP:
    """Use one bounded getter connection throughout the move test."""
    def __init__(self, ip, timeout=0.35):
        self.sock=socket.create_connection((ip,8080),timeout=timeout)
        self.sock.settimeout(timeout);self.buffer=b'';self.timeout=timeout
    def get(self):
        unexpected=[]
        for _ in range(3):
            self.sock.sendall(b'{"command":"get_current_arm_state"}\r\n')
            while b'\n' not in self.buffer:
                chunk=self.sock.recv(4096)
                if not chunk: raise ConnectionError('TCP arm-state stream closed')
                self.buffer+=chunk
                if len(self.buffer)>65536: raise ValueError('TCP response exceeded bound')
            line,self.buffer=self.buffer.split(b'\n',1)
            document=json.loads(line)
            if 'arm_state' in document:return document['arm_state']
            unexpected.append(document)
        raise RuntimeError(f'no arm_state in 3 TCP getter replies: {unexpected!r}')
    def close(self): self.sock.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--alignment',type=Path,required=True)
    p.add_argument('--urdf',type=Path,required=True)
    p.add_argument('--collision-plan',type=Path,required=True,
        help='precomputed swept bare-arm collision check for this exact baseline')
    p.add_argument('--monitor-proof',type=Path,
        help='required 20s persistent-TCP stability report when executing')
    p.add_argument('--arm-ip',default='192.168.124.18')
    p.add_argument('--amplitude-deg',type=float,default=5)
    p.add_argument('--segment-timeout-s',type=float,default=60)
    p.add_argument('--speed-percent',type=int,default=5)
    p.add_argument('--execute',action='store_true')
    p.add_argument('--onsite-ready',action='store_true')
    p.add_argument('--return-from-target-axis',type=int,choices=range(1,7),
        help='return one already reached collision-plan target to its prechecked baseline')
    a=p.parse_args()
    if not 0<a.amplitude_deg<=5:p.error('this acceptance tool is bounded to 5 degrees')
    if not 1<=a.speed_percent<=10:p.error('acceptance speed is limited to 1..10 percent')
    if a.output.exists():p.error('refuse overwriting an existing acceptance record')
    a.output.mkdir(parents=True)
    alignment=json.loads(a.alignment.read_text())
    if not alignment.get('alignment_numeric_pass') or alignment.get('evaluated_tip') not in ('controller_tip','controller_calibrated_Link6'):
        raise RuntimeError('controller-calibrated terminal alignment not verified')
    if a.execute:
        if not a.onsite_ready or not a.monitor_proof:
            raise RuntimeError('onsite-ready confirmation and persistent TCP monitor proof required')
        proof=json.loads(a.monitor_proof.read_text())
        if proof.get('duration_s',0)<20 or proof.get('samples',0)<80 or proof.get('errors') or proof.get('timeouts'):
            raise RuntimeError('persistent TCP monitor proof failed')
        proof_rows=proof.get('rows',[])
        if len(proof_rows)<80 or max(x.get('latency_ms',1e9) for x in proof_rows)>100:
            raise RuntimeError('persistent TCP latency exceeded 100ms during stability proof')
        proof_joint=np.asarray(proof_rows[-1].get('joint',[]),dtype=float)/1000
        if proof_joint.shape!=(6,):raise RuntimeError('monitor proof has no six-axis state')
    collision=json.loads(a.collision_plan.read_text())
    if not collision.get('all_bare_arm_paths_collision_free'):
        raise RuntimeError('bare-arm collision gate did not pass')
    rclpy.init();n=rclpy.create_node('commissioning_small_motion')
    last={};received={};acks=[];events=[]
    def cb(key,m):last[key]=m;received[key]=time.monotonic()
    def ack(m):acks.append((time.monotonic(),m.data))
    subs=[n.create_subscription(JointState,'/joint_states',lambda m:cb('joints',m),qos_profile_sensor_data),
        n.create_subscription(Jointenflag,'/rm_driver/udp_joint_en_flag',lambda m:cb('enable',m),qos_profile_sensor_data),
        n.create_subscription(Jointerrorcode,'/rm_driver/udp_joint_error_code',lambda m:cb('errors',m),qos_profile_sensor_data),
        n.create_subscription(Bool,'/rm_driver/movej_result',ack,10)]
    pub=n.create_publisher(Movej,'/rm_driver/movej_cmd',10) if a.execute else None
    stop=n.create_publisher(Empty,'/rm_driver/move_stop_cmd',10) if a.execute else None
    tcp=PersistentTCP(a.arm_ip)
    log=(a.output/'events.jsonl').open('w',buffering=1)
    def record(kind,**kw):
        row=dict(event=kind,wall_time_s=time.time(),**kw);events.append(row)
        log.write(json.dumps(row)+'\n');print(json.dumps(row),flush=True)
    def spin(seconds):
        until=time.monotonic()+seconds
        while rclpy.ok() and time.monotonic()<until:rclpy.spin_once(n,timeout_sec=min(0.02,max(0,until-time.monotonic())))
    def checked_state():
        spin(0.03)
        for key in ('joints','enable','errors'):
            if key not in last or time.monotonic()-received[key]>0.3:
                raise RuntimeError('missing/stale ROS '+key)
        if len(last['enable'].joint_en_flag)!=6 or not all(last['enable'].joint_en_flag):
            raise RuntimeError('joint disabled')
        if len(last['errors'].joint_error)!=6 or any(last['errors'].joint_error):
            raise RuntimeError('joint alarm')
        start=time.monotonic();state=tcp.get()
        if time.monotonic()-start>tcp.timeout:raise RuntimeError('persistent TCP watchdog deadline exceeded')
        if any(state['err']):raise RuntimeError('TCP controller alarm')
        q=np.array(state['joint'],dtype=float)/1000
        if q.shape!=(6,) or not np.isfinite(q).all():raise RuntimeError('invalid TCP joints')
        # Official driver DEGREE_RAD is 0.01745, not exact pi/180. Undo only
        # for this independent feedback comparison; command units remain rad.
        mapping=dict(zip(last['joints'].name,last['joints'].position))
        rosq=np.array([mapping[f'joint{i}'] for i in range(1,7)])/0.01745
        if np.max(abs(rosq-q))>0.5:raise RuntimeError('ROS/TCP mismatch; possible stale UDP')
        return q
    status='not_executed';reason='';baseline=None
    try:
        spin(2)
        baseline=checked_state()
        if a.execute and np.max(abs(baseline-proof_joint))>0.05:
            raise RuntimeError('TCP stability proof is from a different arm posture')
        if not a.return_from_target_axis and np.max(abs(baseline-np.array(collision['baseline_deg'])))>0.05:
            raise RuntimeError('collision plan baseline changed >0.05deg')
        root=ET.parse(a.urdf).getroot()
        lo=np.array([float(root.find(f"joint[@name='joint{i}']/limit").get('lower')) for i in range(1,7)])*180/math.pi
        hi=np.array([float(root.find(f"joint[@name='joint{i}']/limit").get('upper')) for i in range(1,7)])*180/math.pi
        lo=np.maximum(lo,[-178,-130,-135,-178,-128,-360])
        hi=np.minimum(hi,[178,130,135,178,128,360])
        targets=[]
        for i in range(6):
            q=baseline.copy();direction=1 if hi[i]-q[i]>=q[i]-lo[i] else -1
            q[i]+=direction*a.amplitude_deg
            if np.any(q<lo+0.25) or np.any(q>hi-0.25):raise RuntimeError('limit margin gate failed')
            targets.append(q.tolist())
        if not a.return_from_target_axis and np.max(abs(np.array(targets)-np.array(collision['targets_deg'])))>0.05:
            raise RuntimeError('collision checked targets differ')
        plan=dict(baseline_deg=baseline.tolist(),targets_deg=targets,speed_percent=a.speed_percent,
            amplitude_deg=a.amplitude_deg,return_after_each=True,model_tip='controller-calibrated Link6')
        (a.output/'plan.json').write_text(json.dumps(plan,indent=2)+'\n');record('preflight_pass',**plan)
        if a.return_from_target_axis:
            i=a.return_from_target_axis-1
            reached=np.array(collision['targets_deg'][i],dtype=float)
            returned=np.array(collision['baseline_deg'],dtype=float)
            if np.max(abs(baseline-reached))>0.25:raise RuntimeError('current state is not the previously reached checked target')
            if not a.execute:raise RuntimeError('return-only requires execution mode')
            if not a.onsite_ready:raise RuntimeError('onsite supervision flag required')
            if pub.get_subscription_count()!=1 or len(n.get_publishers_info_by_topic('/rm_driver/movej_cmd'))!=1:
                raise RuntimeError('official MoveJ channel is not isolated')
            record('authorization',scope=f'return axis {i+1} from recorded 5deg target at speed {a.speed_percent}%')
            msg=Movej();msg.dof=6;msg.speed=a.speed_percent;msg.block=False;msg.trajectory_connect=0;msg.joint=np.deg2rad(returned).tolist()
            sent=time.monotonic();pub.publish(msg);record('command',axis=i+1,phase='return-only',target_deg=returned.tolist(),joint_rad=list(msg.joint))
            settled=None
            while time.monotonic()-sent<a.segment_timeout_s:
                spin(0.1);q=checked_state()
                if np.max(np.delete(abs(q-reached),i))>0.25:raise RuntimeError('non-commanded axis drift >0.25deg')
                if abs(q[i]-reached[i])>5.35:raise RuntimeError('return path exceeded motion envelope')
                if any(not accepted for ts,accepted in acks if ts>=sent):raise RuntimeError('driver rejected return command')
                err=float(np.max(abs(q-returned)))
                if err<0.08:
                    if settled is None:settled=time.monotonic()
                    if time.monotonic()-settled>0.3 and any(accepted for ts,accepted in acks if ts>=sent):
                        record('arrived',axis=i+1,phase='return-only',elapsed_s=time.monotonic()-sent,max_target_error_deg=err,q_deg=q.tolist());break
                else:settled=None
            else:raise RuntimeError('return-only arrival timeout')
            status='return_only_pass';record('complete',final_deg=checked_state().tolist())
            return 0
        if not a.execute:
            status='dry_run_pass';return 0
        if not a.onsite_ready:raise RuntimeError('onsite supervision flag required')
        if pub.get_subscription_count()!=1:raise RuntimeError('expected one official MoveJ subscriber')
        if len(n.get_publishers_info_by_topic('/rm_driver/movej_cmd'))!=1:
            raise RuntimeError('another command publisher exists')
        record('authorization',scope=f'User authorized supervised single-axis {a.amplitude_deg:g}deg, speed{a.speed_percent}%, return each')
        for i,target in enumerate(targets):
            q=checked_state()
            if np.max(abs(q-baseline))>0.12:raise RuntimeError('not at baseline before next axis')
            for phase,goal in [('out',np.array(target)),('return',baseline)]:
                msg=Movej();msg.dof=6;msg.speed=a.speed_percent;msg.block=False;msg.trajectory_connect=0
                msg.joint=np.deg2rad(goal).tolist()
                sent=time.monotonic();pub.publish(msg)
                record('command',axis=i+1,phase=phase,target_deg=goal.tolist(),joint_rad=list(msg.joint))
                settled=None
                while time.monotonic()-sent<a.segment_timeout_s:
                    spin(0.1);q=checked_state()
                    other=np.delete(abs(q-baseline),i)
                    if np.max(other)>0.25:raise RuntimeError('non-commanded axis drift >0.25deg')
                    if abs(q[i]-baseline[i])>a.amplitude_deg+0.35:raise RuntimeError('motion envelope exceeded')
                    if any(not accepted for ts,accepted in acks if ts>=sent):raise RuntimeError('driver rejected MoveJ')
                    error=float(np.max(abs(q-goal)))
                    record('feedback',axis=i+1,phase=phase,q_deg=q.tolist(),max_target_error_deg=error)
                    if error<0.08:
                        if settled is None:settled=time.monotonic()
                        if time.monotonic()-settled>0.3 and any(accepted for ts,accepted in acks if ts>=sent):
                            record('arrived',axis=i+1,phase=phase,elapsed_s=time.monotonic()-sent,
                                max_target_error_deg=error,q_deg=q.tolist());break
                    else:settled=None
                else:raise RuntimeError('arrival timeout')
        status='six_axes_out_and_return_pass';record('complete',final_deg=checked_state().tolist())
    except (Exception,KeyboardInterrupt) as e:
        status='aborted';reason=repr(e)
        if stop is not None:
            stop.publish(Empty());spin(0.3)
        record('abort',reason=reason,stop_requested=stop is not None,
            note='no automatic return after failure; onsite operator retains E-stop')
    finally:
        (a.output/'summary.json').write_text(json.dumps(dict(status=status,reason=reason,
            executed=a.execute,baseline_deg=baseline.tolist() if baseline is not None else None,
            arrivals=[r for r in events if r['event']=='arrived']),indent=2)+'\n')
        tcp.close()
        log.close();n.destroy_node();rclpy.shutdown()
    return 0 if status=='six_axes_out_and_return_pass' else 1


if __name__=='__main__':sys.exit(main())
