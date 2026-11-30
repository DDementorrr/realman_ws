#!/usr/bin/env python3
"""Manually started, supervised RM65 ROS joint demo. Default is preview only."""
import argparse
import csv
import hashlib
import json
import math
import select
import signal
import socket
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosidl_runtime_py.convert import message_to_ordereddict
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped, Point
from std_msgs.msg import Bool, Empty, String
from visualization_msgs.msg import Marker, MarkerArray
from rm_ros_interfaces.msg import Movej, Jointenflag, Jointerrorcode
from commissioning_arm_feedback import fk

HW=Path(__file__).resolve().parent.parent
TOOLS=HW/'tools'


class StateTCP:
    """Correlate replies by type, log everything, retain a total deadline."""
    def __init__(self,ip,record):
        self.sock=socket.create_connection((ip,8080),timeout=.35)
        self.buffer=b'';self.record=record
    def get(self):
        deadline=time.monotonic()+.35
        self.sock.settimeout(.35)
        self.sock.sendall(b'{"command":"get_current_arm_state"}\r\n')
        skipped=0
        while time.monotonic()<deadline:
            while b'\n' not in self.buffer:
                self.sock.settimeout(max(.001,deadline-time.monotonic()))
                chunk=self.sock.recv(4096)
                if not chunk:raise ConnectionError('TCP closed')
                self.buffer+=chunk
                if len(self.buffer)>65536:raise ValueError('TCP response too large')
            line,self.buffer=self.buffer.split(b'\n',1)
            document=json.loads(line);self.record('tcp_reply',response=document)
            if time.monotonic()>deadline:raise TimeoutError('TCP total deadline exceeded')
            if document.get('state')=='current_arm_state' and 'arm_state' in document:
                return document['arm_state']
            skipped+=1
            if skipped>=8:raise RuntimeError('too many unrelated TCP replies')
        raise TimeoutError('no current_arm_state within 350ms')
    def close(self):self.sock.close()


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--axes',type=int,nargs='+',choices=range(1,7),default=[1])
    p.add_argument('--delta-deg',type=float,default=5,help='magnitude; auto direction uses larger limit margin')
    p.add_argument('--direction',choices=['auto','positive','negative'],default='auto')
    p.add_argument('--speed-percent',type=int,default=5)
    p.add_argument('--arm-ip',default='192.168.124.18')
    p.add_argument('--execute',action='store_true',help='requires per-axis terminal confirmation')
    p.add_argument('--output',type=Path)
    p.add_argument('--stable-seconds',type=float,default=20)
    p.add_argument('--preview-hold-seconds',type=float,default=30,help='seconds to display each nonexecuting preview')
    a=p.parse_args()
    if not 0<a.delta_deg<=5 or not 1<=a.speed_percent<=5:p.error('delta must be (0,5]deg; speed must be 1..5%')
    if not math.isfinite(a.stable_seconds) or not 1<=a.preview_hold_seconds<=600:p.error('finite stability window and preview hold 1..600s required')
    if a.stable_seconds<2:p.error('stability window must be >=2s')
    if len(set(a.axes))!=len(a.axes):p.error('duplicate axes')
    if a.execute and (not sys.stdin.isatty() or a.stable_seconds<20):
        p.error('execution needs an interactive terminal and >=20s stability window')
    out=a.output or HW/'records'/('joint-demo-'+datetime.now().strftime('%Y%m%d-%H%M%S'))
    if out.exists():p.error('output exists; choose a new directory')
    out.mkdir(parents=True);log=(out/'events.jsonl').open('w',buffering=1)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    def interrupted(signum,frame):raise KeyboardInterrupt(f'signal {signum}')
    signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)
    node=rclpy.create_node('rm65_manual_joint_demo')
    latest={};received={};acks=[];stop_acks=[];arrivals=[];baseline=None;tcp=None
    result='preflight_failed';reason='';in_flight=False
    def record(event,**kwargs):
        row=dict(event=event,wall_time_s=time.time(),monotonic_s=time.monotonic(),**kwargs)
        log.write(json.dumps(row)+'\n')
        if event not in ('tcp_reply','feedback','ros_feedback'):print(json.dumps(row,ensure_ascii=False),flush=True)
    def callback(key,m):
        latest[key]=m;received[key]=time.monotonic()
        # Record bounded ROS samples, including source stamp and receive time.
        if time.monotonic()-received.get('logged_'+key,0)>.1:
            record('ros_feedback',key=key,message=message_to_ordereddict(m));received['logged_'+key]=time.monotonic()
    def acknowledgement(kind,queue,m):
        queue.append((time.monotonic(),m.data));record('acknowledgement',kind=kind,accepted=m.data)
    subscriptions=[node.create_subscription(ty,topic,lambda m,k=key:callback(k,m),qos_profile_sensor_data)
        for key,ty,topic in [('joints',JointState,'/joint_states'),('enable',Jointenflag,'/rm_driver/udp_joint_en_flag'),
                            ('errors',Jointerrorcode,'/rm_driver/udp_joint_error_code')]]
    subscriptions.extend([
        node.create_subscription(Bool,'/rm_driver/movej_result',lambda m:acknowledgement('movej',acks,m),10),
        node.create_subscription(Bool,'/rm_driver/move_stop_result',lambda m:acknowledgement('stop',stop_acks,m),10)])
    retained=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    marker_pub=node.create_publisher(MarkerArray,'/joint_demo/markers',retained)
    goal_pub=node.create_publisher(PoseStamped,'/joint_demo/goal_pose',retained)
    status_pub=node.create_publisher(String,'/joint_demo/status',retained)
    goal_joints_pub=node.create_publisher(JointState,'/joint_demo/goal_joints',retained)
    command=node.create_publisher(Movej,'/rm_driver/movej_cmd',10) if a.execute else None
    stop=node.create_publisher(Empty,'/rm_driver/move_stop_cmd',10) if a.execute else None
    def spin(dt):
        until=time.monotonic()+dt
        while time.monotonic()<until:rclpy.spin_once(node,timeout_sec=min(.02,max(0,until-time.monotonic())))
    def state():
        spin(.02)
        for key in ('joints','enable','errors'):
            if key not in latest or time.monotonic()-received[key]>.3:raise RuntimeError('ROS missing/stale: '+key)
        en=list(latest['enable'].joint_en_flag);err=list(latest['errors'].joint_error)
        if len(en)!=6 or not all(en) or len(err)!=6 or any(err):raise RuntimeError('disabled joint or ROS alarm')
        raw=tcp.get()
        if 'err' not in raw or any(raw['err']):raise RuntimeError('TCP error field missing or alarm set')
        q=np.array(raw['joint'],float)/1000
        if q.shape!=(6,) or not np.isfinite(q).all():raise RuntimeError('invalid TCP joints')
        mapping=dict(zip(latest['joints'].name,latest['joints'].position))
        # Current vendor driver uses 0.01745 deg->rad; compare like units.
        udp=np.array([mapping[f'joint{i}'] for i in range(1,7)])/0.01745
        if np.max(abs(udp-q))>.5:raise RuntimeError('TCP/ROS joints disagree >0.5deg')
        record('feedback',q_deg=q.tolist(),udp_deg=udp.tolist(),controller_pose_raw=raw.get('pose'))
        return q,raw
    def preview(start,goal,axis,label):
        transforms=[fk(urdf,np.deg2rad(q)) for q in np.linspace(start,goal,31)]
        markers=MarkerArray();line=Marker();line.header.frame_id='base_link';line.header.stamp=node.get_clock().now().to_msg()
        line.ns='joint_demo';line.id=0;line.type=Marker.LINE_STRIP;line.action=Marker.ADD;line.pose.orientation.w=1.
        line.scale.x=.004;line.color.r=1.;line.color.g=.65;line.color.a=1.
        line.points=[Point(x=float(t[0,3]),y=float(t[1,3]),z=float(t[2,3])) for t in transforms];markers.markers.append(line)
        t=transforms[-1]
        for axis_index,color in enumerate(((1.,0.,0.),(0.,1.,0.),(0.,0.,1.))):
            axis_marker=Marker();axis_marker.header=line.header;axis_marker.ns='joint_demo_axes';axis_marker.id=axis_index
            axis_marker.type=Marker.LINE_STRIP;axis_marker.action=Marker.ADD;axis_marker.pose.orientation.w=1.
            axis_marker.scale.x=.006;axis_marker.color.r=color[0];axis_marker.color.g=color[1];axis_marker.color.b=color[2];axis_marker.color.a=1.
            axis_origin=t[:3,3];axis_tip=axis_origin+t[:3,axis_index]*.09
            axis_marker.points=[Point(x=float(v[0]),y=float(v[1]),z=float(v[2])) for v in (axis_origin,axis_tip)]
            markers.markers.append(axis_marker)
        text=Marker();text.header=line.header;text.ns='joint_demo';text.id=1;text.type=Marker.TEXT_VIEW_FACING
        text.pose.orientation.w=1.;text.pose.position.z=.8;text.scale.z=.035;text.color.r=1.;text.color.g=1.;text.color.a=1.
        text.text=f'Joint {axis} {label}: {goal[axis-1]-start[axis-1]:+.2f} deg @ {a.speed_percent}%';markers.markers.append(text)
        marker_pub.publish(markers)
        pose=PoseStamped();pose.header=line.header;t=transforms[-1];q=Rotation.from_matrix(t[:3,:3]).as_quat()
        pose.pose.position=Point(x=float(t[0,3]),y=float(t[1,3]),z=float(t[2,3]))
        pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=map(float,q)
        goal_pub.publish(pose)
        js=JointState();js.header=line.header;js.name=[f'joint{i}' for i in range(1,7)];js.position=np.deg2rad(goal).tolist();goal_joints_pub.publish(js)
        status_pub.publish(String(data=text.text));record('preview',axis=axis,phase=label,start_deg=start.tolist(),goal_deg=goal.tolist())
    def collision(start,goal,axis):
        request=out/f'collision-request-axis{axis}.json';request.write_text(json.dumps(dict(urdf=str(urdf),start_deg=start.tolist(),goal_deg=goal.tolist())))
        checked=subprocess.run([str(HW/'.venv-reachability/bin/python'),str(TOOLS/'joint_demo_collision.py'),str(request)],capture_output=True,text=True,timeout=30)
        record('collision_check',axis=axis,returncode=checked.returncode,stdout=checked.stdout,stderr=checked.stderr)
        if checked.returncode:raise RuntimeError('bare-arm collision/limit check failed')
    def move(axis,phase,goal,base):
        nonlocal in_flight
        current,_=state();preview(current,goal,axis,phase)
        if command.get_subscription_count()!=1 or len(node.get_publishers_info_by_topic('/rm_driver/movej_cmd'))!=1:
            raise RuntimeError('expected only this publisher and one official MoveJ subscriber')
        msg=Movej();msg.dof=6;msg.speed=a.speed_percent;msg.block=False;msg.trajectory_connect=0;msg.joint=np.deg2rad(goal).tolist()
        sent=time.monotonic();in_flight=True;command.publish(msg)
        record('command',axis=axis,phase=phase,speed_percent=msg.speed,joint_rad=list(msg.joint),target_deg=goal.tolist())
        settled=None
        while time.monotonic()-sent<60:
            spin(.1);q,_=state()
            if np.max(np.delete(abs(q-base),axis-1))>.25:raise RuntimeError('other joint drift >0.25deg')
            if abs(q[axis-1]-base[axis-1])>a.delta_deg+.35:raise RuntimeError('movement exceeded envelope')
            if any(not ok for ts,ok in acks if ts>=sent):raise RuntimeError('MoveJ rejected')
            error=float(np.max(abs(q-goal)))
            if error<.08:
                if settled is None:settled=time.monotonic()
                if time.monotonic()-settled>.5 and any(ok for ts,ok in acks if ts>=sent):
                    row=dict(axis=axis,phase=phase,elapsed_s=time.monotonic()-sent,error_max_deg=error,q_deg=q.tolist())
                    arrivals.append(row);record('arrived',**row);in_flight=False;return
            else:settled=None
        raise TimeoutError('60s arrival timeout')
    try:
        record('run',arguments={k:str(v) if isinstance(v,Path) else v for k,v in vars(a).items()},mode='execute' if a.execute else 'preview')
        # 只读读取控制器DH，并与固定碰撞基准模型进行末轴参数核对。
        measured=subprocess.run([str(TOOLS/'probe_rm65_dh'),a.arm_ip],capture_output=True,text=True,timeout=10,check=True)
        dh=out/'controller-dh.json';dh.write_text(measured.stdout)
        urdf=HW/'src/realman_rm65/rm_description/urdf/rm65b.urdf'
        manifest=json.loads((urdf.parents[1]/'config/model_manifest.json').read_text())
        controller_d6=float(json.loads(dh.read_text())['controller_dh']['d'][5])
        if abs(controller_d6-manifest['controller_d6_m'])>1e-6:
            raise RuntimeError('控制器末轴DH与固定碰撞模型不一致；停止本次验证')
        record('model',urdf=str(urdf),sha256=hashlib.sha256(urdf.read_bytes()).hexdigest())
        root=ET.parse(urdf).getroot();limits=np.array([[float(root.find(f"joint[@name='joint{i}']/limit").get(k)) for k in ('lower','upper')] for i in range(1,7)])*180/math.pi
        limits[:,0]=np.maximum(limits[:,0],[-178,-130,-135,-178,-128,-360]);limits[:,1]=np.minimum(limits[:,1],[178,130,135,178,128,360])
        tcp=StateTCP(a.arm_ip,record)
        # ROS discovery and the first UDP callback can take longer than one second.
        ready_deadline=time.monotonic()+5
        while time.monotonic()<ready_deadline:
            spin(.1)
            if all(k in received and time.monotonic()-received[k]<.3 for k in ('joints','enable','errors')):break
        else:raise RuntimeError('ROS feedback did not become fresh within 5s')
        stable=[];begin=time.monotonic()
        while time.monotonic()-begin<a.stable_seconds:
            q,_=state();stable.append(q);spin(.1)
        if np.max(np.ptp(stable,axis=0))>.05:raise RuntimeError('arm moved during stability window >0.05deg')
        baseline=np.median(stable,axis=0)
        # Check control frame and FK against controller before any command.
        for getter in ('get_current_tool_frame','get_current_work_frame'):
            raw=subprocess.run([sys.executable,str(TOOLS/'rm65_tcp_readonly.py'),'--arm-ip',a.arm_ip,'--command',getter],capture_output=True,text=True,timeout=5,check=True)
            data=json.loads(raw.stdout);record('frame_check',response=data)
            frame=data['response']
            if 'pose' not in frame or any(abs(x)>0 for x in frame['pose']):raise RuntimeError('nonidentity controller tool/work frame; dedicated frame adaptation required')
        q,raw=state();T=fk(urdf,np.deg2rad(q));position=np.array(raw['pose'][:3])/1e6
        orientation=Rotation.from_euler('xyz',np.array(raw['pose'][3:])/1000)
        pe=float(np.linalg.norm(T[:3,3]-position));ae=float((Rotation.from_matrix(T[:3,:3]).inv()*orientation).magnitude())
        record('alignment',position_error_m=pe,rotation_error_deg=math.degrees(ae))
        if pe>.002 or ae>math.radians(.5):raise RuntimeError('FK/controller alignment failed')
        for axis in a.axes:
            i=axis-1;q,_=state()
            if np.max(abs(q-baseline))>.12:raise RuntimeError('posture changed since stable baseline')
            direction=1 if limits[i,1]-baseline[i]>=baseline[i]-limits[i,0] else -1
            if a.direction!='auto':direction=1 if a.direction=='positive' else -1
            goal=baseline.copy();goal[i]+=direction*a.delta_deg
            if np.any(goal<limits[:,0]+.25) or np.any(goal>limits[:,1]-.25):raise RuntimeError('joint limit margin <0.25deg')
            collision(baseline,goal,axis);preview(baseline,goal,axis,'out')
            if not a.execute:spin(a.preview_hold_seconds);continue
            print(f'\n关节 {axis}: {baseline[i]:.3f} -> {goal[i]:.3f} -> {baseline[i]:.3f} deg; speed {a.speed_percent}%.\n确认清空空间并持有实体急停，输入 GO 后回车执行此轴，其他输入退出：',flush=True)
            # Keep feedback and Ctrl+C responsive while awaiting manual input.
            while not select.select([sys.stdin],[],[],0)[0]:spin(.05)
            operator_input=sys.stdin.readline().strip()
            record('operator_confirmation',axis=axis,accepted=operator_input.upper()=='GO')
            if operator_input.upper()!='GO':raise RuntimeError('operator declined next axis (enter GO or go to execute)')
            q,_=state()
            if np.max(abs(q-baseline))>.05:raise RuntimeError('posture changed while waiting for confirmation')
            move(axis,'out',goal,baseline);move(axis,'return',baseline,baseline)
        result='selected_axes_pass' if a.execute else 'preview_pass'
        record('complete',result=result);status_pub.publish(String(data=result));spin(.5)
    except (Exception,KeyboardInterrupt) as e:
        reason=repr(e);result='aborted';record('abort',reason=reason,in_flight=in_flight)
        if in_flight and stop is not None:
            sent=time.monotonic();stop.publish(Empty());spin(.5)
            record('stop_request',acknowledged=any(ok for ts,ok in stop_acks if ts>=sent))
            # Verify stationarity over 1s. No automatic return on fault.
            try:
                samples=[];begin=time.monotonic()
                while time.monotonic()-begin<1.0:q,_=state();samples.append(q);spin(.1)
                drift=float(np.max(np.ptp(samples,axis=0)))
                record('stop_stationarity',max_drift_deg=drift,passed=drift<.05)
            except Exception as stop_error:record('stop_verification_failed',reason=repr(stop_error))
        status_pub.publish(String(data='ABORTED: '+reason));spin(.2)
    finally:
        summary=dict(result=result,reason=reason,execute=a.execute,axes=a.axes,speed_percent=a.speed_percent,
            delta_deg=a.delta_deg,baseline_deg=baseline.tolist() if baseline is not None else None,arrivals=arrivals)
        (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        fields=['axis','phase','elapsed_s','error_max_deg']
        with (out/'arrivals.csv').open('w')as f:
            writer=csv.DictWriter(f,fieldnames=fields);writer.writeheader();writer.writerows({k:r[k] for k in fields} for r in arrivals)
        if tcp:tcp.close()
        node.destroy_node();rclpy.shutdown();log.close();print('记录目录：',out,flush=True)
    return 0 if result in ('selected_axes_pass','preview_pass') else 1


if __name__=='__main__':raise SystemExit(main())
