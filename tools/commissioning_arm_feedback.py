#!/usr/bin/env python3
"""Bounded read-only ROS/TCP/URDF alignment check. No command publishers."""
import argparse
import json
import math
import socket
import time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import rclpy
from geometry_msgs.msg import Pose
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.convert import message_to_ordereddict
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import JointState
from rm_ros_interfaces.msg import Jointenflag, Jointerrorcode, Jointspeed, Rmerr


def tcp_get(ip):
    with socket.create_connection((ip,8080),timeout=1) as s:
        s.settimeout(1);s.sendall(b'{"command":"get_current_arm_state"}\r\n')
        data=b''
        while b'\n' not in data and len(data)<65536:
            b=s.recv(4096)
            if not b: break
            data+=b
        return json.loads(data)


def fk(urdf, q):
    root=ET.parse(urdf).getroot()
    T=np.eye(4)
    for i,angle in enumerate(q,1):
        j=root.find(f"joint[@name='joint{i}']")
        o=j.find('origin');A=np.eye(4)
        A[:3,3]=np.fromstring(o.get('xyz','0 0 0'),sep=' ')
        A[:3,:3]=Rotation.from_euler('xyz',np.fromstring(o.get('rpy','0 0 0'),sep=' ')).as_matrix()
        axis=np.fromstring(j.find('axis').get('xyz'),sep=' ')
        B=np.eye(4);B[:3,:3]=Rotation.from_rotvec(axis*angle).as_matrix()
        T=T@A@B
    return T


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--urdf',type=Path,required=True)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--arm-ip',default='192.168.124.18')
    p.add_argument('--seconds',type=float,default=15)
    p.add_argument('--controller-dh',type=Path,
                   help='read-only DH snapshot; adapt only a pure terminal-d difference')
    p.add_argument('--tip-label',default='standard_Link6')
    a=p.parse_args();a.output.parent.mkdir(parents=True,exist_ok=True)
    rclpy.init();n=rclpy.create_node('commissioning_arm_feedback')
    latest,times={},{}
    def cb(key,m):
        latest[key]=m;times.setdefault(key,[]).append(time.monotonic())
    specs={'joints':('/joint_states',JointState),'pose':('/rm_driver/udp_arm_position',Pose),
        'enable':('/rm_driver/udp_joint_en_flag',Jointenflag),
        'errors':('/rm_driver/udp_joint_error_code',Jointerrorcode),
        'speed':('/rm_driver/udp_joint_speed',Jointspeed),'arm_errors':('/rm_driver/udp_rm_err',Rmerr)}
    subs=[n.create_subscription(ty,t,lambda m,k=k:cb(k,m),qos_profile_sensor_data) for k,(t,ty) in specs.items()]
    start=time.monotonic()
    while time.monotonic()-start<a.seconds:rclpy.spin_once(n,timeout_sec=0.05)
    elapsed=time.monotonic()-start
    result=dict(duration_s=elapsed,topics={k:dict(topic=specs[k][0],count=len(ts),
        window_hz=len(ts)/elapsed,silence_s=time.monotonic()-ts[-1]) for k,ts in times.items()},
        latest={k:message_to_ordereddict(v) for k,v in latest.items()},
        caution='ROS rate is timer rate, not a guarantee of UDP freshness. TCP provides independent static cross-check.')
    tcp=tcp_get(a.arm_ip);result['tcp']=tcp
    joint=latest.get('joints');pose=latest.get('pose')
    passed=False
    if joint and pose:
        mapping=dict(zip(joint.name,joint.position))
        q=np.array([mapping[f'joint{i}'] for i in range(1,7)])
        T=fk(a.urdf,q)
        if a.controller_dh:
            dh=json.loads(a.controller_dh.read_text())
            if dh['controller_dh_rc']!=0:raise RuntimeError('DH query failed')
            for key in ('d','a','alpha','offset'):
                for i,(x,y) in enumerate(zip(dh['controller_dh'][key],dh['factory_dh'][key])):
                    if (key,i)!=('d',5) and abs(x-y)>1e-6:
                        raise RuntimeError('Not a pure terminal-d difference')
            delta=dh['controller_dh']['d'][5]-dh['factory_dh']['d'][5]
            T[:3,3]+=T[:3,:3]@np.array([0,0,delta])
            result['evaluated_tip']='controller_tip'
            result['Link6_T_controller_tip_z_m']=delta
        else:
            result['evaluated_tip']='standard_Link6'
        tp=np.array([pose.position.x,pose.position.y,pose.position.z])
        R=Rotation.from_quat([pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w])
        poserr=float(np.linalg.norm(T[:3,3]-tp))
        roterr=float((Rotation.from_matrix(T[:3,:3]).inv()*R).magnitude())
        state=tcp['arm_state'];tq=np.array(state['joint'])/1000
        qerr=float(np.max(abs(np.rad2deg(q)-tq)))
        passed=bool(poserr<0.002 and roterr<math.radians(0.5) and qerr<0.05
            and np.isfinite(q).all() and state['err']==[0]
            and len(latest['enable'].joint_en_flag)==6 and all(latest['enable'].joint_en_flag)
            and len(latest['errors'].joint_error)==6 and not any(latest['errors'].joint_error)
            and not any(latest['arm_errors'].err))
        result.update(evaluated_tip=a.tip_label,q_rad=q.tolist(),q_deg=np.rad2deg(q).tolist(),fk_matrix=T.tolist(),
            fk_udp_position_error_m=poserr,fk_udp_rotation_error_deg=math.degrees(roterr),
            tcp_ros_joint_error_max_deg=qerr,alignment_numeric_pass=passed)
    a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    n.destroy_node();rclpy.shutdown();return 0 if passed else 1


if __name__=='__main__':raise SystemExit(main())
