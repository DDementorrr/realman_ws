#!/usr/bin/env python3
"""实机逐码巡检：实时视觉选点、MoveIt 碰撞规划、官方 MoveJ 执行。

正常流程逐目标规划并回 Home；测试时可单独生成全程预览。
运动发布器仅在现场明确输入 EXECUTE 后初始化，不使用 CANFD 透传。
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import select
import signal
import socket
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.parameter import Parameter
from rcl_interfaces.srv import GetParameters, SetParameters
from sensor_msgs.msg import JointState
from scipy.spatial.transform import Rotation
from geometry_msgs.msg import Pose, PoseStamped
from rclpy.time import Time
from visualization_msgs.msg import Marker, MarkerArray
from std_msgs.msg import Bool, Empty, String
from moveit_msgs.msg import (Constraints, JointConstraint, RobotState,
                             DisplayTrajectory, RobotTrajectory)
from moveit_msgs.srv import GetMotionPlan, GetPlanningScene, GetPositionFK, GetPositionIK
from rosidl_runtime_py.convert import message_to_ordereddict
from rm_ros_interfaces.msg import Movej, Jointenflag, Jointerrorcode
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from inspection_pkg.site_inspection_walkthrough import Walkthrough
from inspection_pkg import targets
from inspection_core.viewpoints import CAMERA_ROLL_DEG
from inspection_core.joint_paths import ordered_joint_positions, turning_points
from inspection_pkg.inspection_safety import (NAMES, MARGIN, validate_speed,
                                              VELOCITY_CAPS, scene_content)

ROOT = Path(__file__).resolve().parents[3]


def planning_defaults():
    # 共用规划默认值随实机镜像发布，显式命令行参数可覆盖。
    config_relative_path = Path('config/planning/inspection_planning.json')
    source_config = ROOT / config_relative_path
    if source_config.is_file():
        return json.loads(source_config.read_text())

    # 普通安装时从 ament package prefix 向上定位工作区配置，不通过 package share 查找。
    package_prefix = Path(get_package_prefix('inspection_pkg'))
    for workspace_root in (package_prefix.parent, package_prefix.parent.parent):
        workspace_config = workspace_root / config_relative_path
        if workspace_config.is_file():
            return json.loads(workspace_config.read_text())

    return {'planner_id':'RRTConnectkConfigDefault','planning_time_s':2.}

def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()

def state(q):
    return RobotState(is_diff=True, joint_state=JointState(name=NAMES, position=list(map(float,q))))

class ExecutionCancelled(Exception):
    """记录操作者在运动授权前取消的情况。"""

class HardwareAutoInspectionV2(Walkthrough):
    def __init__(self, args):
        super().__init__({'status': 'live_visual_targets'}, args.output)
        self.args = args
        self.last_joint_receive = 0.
        self.events = (self.output/'events.jsonl').open('w', buffering=1)
        self.current_pub = self.node.create_publisher(String, '/inspection/task/state', 10)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.preview_pub = self.node.create_publisher(DisplayTrajectory, '/display_planned_path', qos)
        self.marker_pub = self.node.create_publisher(MarkerArray, '/inspection/task/markers', qos)
        self.clients = {name:self.node.create_client(typ,topic) for name,typ,topic in [
            ('plan',GetMotionPlan,'/plan_kinematic_path'),
            ('fk',GetPositionFK,'/compute_fk'),
            ('ik',GetPositionIK,'/compute_ik'),
            ('scene',GetPlanningScene,'/get_planning_scene')]}
        self.move_group_params = self.node.create_client(GetParameters, '/move_group/get_parameters')
        self.ack = None; self.in_flight = False; self.command = None; self.stop = None
        self.enabled = None; self.errors = None
        self.node.create_subscription(Bool,'/rm_driver/movej_result',self.on_ack,10)
        self.node.create_subscription(Jointenflag,'/rm_driver/udp_joint_en_flag',self.on_enable,10)
        self.node.create_subscription(Jointerrorcode,'/rm_driver/udp_joint_error_code',self.on_error,10)
        self.route = []; self.previews = []
        self.commands_sent=0
        self.target_results=[]
        self.home_return_attempted=False
        self.home_return_status='not_attempted'
        self.flow_error=None
        self.execution_authorized=False
        self.last_view_candidate=None

    def on_joints(self, msg):
        try: ordered_joint_positions(msg.name, msg.position, NAMES)
        except (KeyError, ValueError): return
        super().on_joints(msg)
        self.last_joint_receive = time.monotonic()
    def on_ack(self, msg):
        self.ack = (time.monotonic(), bool(msg.data))
        if self.in_flight:self.event('movej_ack',accepted=bool(msg.data))
    def on_enable(self,msg): self.enabled = (time.monotonic(), list(msg.joint_en_flag))
    def on_error(self,msg): self.errors = (time.monotonic(), list(msg.joint_error))

    def event(self, event, **data):
        row = dict(event=event, wall_time=time.time(), **data)
        self.events.write(json.dumps(row, ensure_ascii=False)+'\n')
        self.current_pub.publish(String(data=json.dumps(row,ensure_ascii=False)))
        self.node.get_logger().info(f'{event}: {data}')

    def call(self,name,req,timeout=30):
        cli=self.clients[name]
        if not cli.wait_for_service(timeout_sec=3): raise RuntimeError(cli.srv_name+' unavailable')
        return self._await(cli.call_async(req),timeout)

    def q(self):
        self.spin(.02)
        if not self.joints or time.monotonic()-self.last_joint_receive>.5:
            raise RuntimeError('Missing/stale arm feedback')
        return ordered_joint_positions(self.joints[-1].name,self.joints[-1].position,NAMES)

    def param(self, names):
        if not self.move_group_params.wait_for_service(timeout_sec=3): raise RuntimeError('MoveIt unavailable')
        return self._await(self.move_group_params.call_async(GetParameters.Request(names=names))).values

    def scene_signature(self):
        req=GetPlanningScene.Request(); req.components.components=4|16|32|64|128|256
        scene=self.call('scene',req).scene
        content=scene_content(message_to_ordereddict(scene))
        (self.output/'scene_latest.json').write_text(json.dumps(content,ensure_ascii=False,indent=2))
        return digest(content)

    def validate_candidate_pose(self, rec):
        if 'target_Link6_matrix' not in rec:
            raise RuntimeError('align_node is outdated: missing target pose residual evidence; restart stack')
        joints = np.asarray(rec['joints'], dtype=float)
        if joints.shape != (6,) or not np.isfinite(joints).all():
            raise RuntimeError('Candidate has invalid joint values')
        camera_roll = rec.get('camera_roll_deg')
        if (getattr(self.args, 'discrete_wrist', True) and
                (camera_roll is None or
                 min(abs(float(camera_roll) - value) for value in CAMERA_ROLL_DEG) > .1)):
            self.event('candidate_rejected', target_id=rec.get('id'),
                       reason='camera_roll_not_discrete', camera_roll_deg=camera_roll,
                       joints_rad=joints.tolist())
            raise RuntimeError('Candidate camera Roll is not one of 0/90/180/270 degrees')
        req=GetPositionFK.Request(robot_state=state(joints),fk_link_names=['Link6'])
        req.header.frame_id='base_link';res=self.call('fk',req)
        if res.error_code.val!=1: raise RuntimeError('Candidate FK failed')
        pose=res.pose_stamped[0].pose;actual=np.eye(4)
        actual[:3,3]=[pose.position.x,pose.position.y,pose.position.z]
        actual[:3,:3]=Rotation.from_quat([pose.orientation.x,pose.orientation.y,pose.orientation.z,pose.orientation.w]).as_matrix()
        target=np.array(rec['target_Link6_matrix'])
        dp=float(np.linalg.norm(actual[:3,3]-target[:3,3]))
        dr=float(Rotation.from_matrix(actual[:3,:3]@target[:3,:3].T).magnitude())
        actual_camera = actual @ self.tcp_camera
        camera_target = np.array(rec['camera_base'])
        camera_dp=float(np.linalg.norm(actual_camera[:3,3]-camera_target[:3,3]))
        camera_dr=float(Rotation.from_matrix(actual_camera[:3,:3]@camera_target[:3,:3].T).magnitude())
        if dp>.001 or dr>np.deg2rad(.5) or camera_dp>.001 or camera_dr>np.deg2rad(.5):
            raise RuntimeError('Candidate fails full Link6/camera pose residual')
        self.event('candidate_residual',target_id=rec['id'],position_m=dp,
                   rotation_deg=float(np.rad2deg(dr)),
                   camera_position_m=camera_dp,
                   camera_rotation_deg=float(np.rad2deg(camera_dr)),
                   camera_roll_deg=camera_roll)

    def tcp_check(self):
        # 只读控制器状态，以独立 TCP 回读核对 ROS 反馈，角度统一为弧度。
        with socket.create_connection((self.args.arm_ip,8080),timeout=2) as sock:
            sock.sendall(b'{"command":"get_current_arm_state"}\r\n')
            data=b''; deadline=time.monotonic()+2
            while time.monotonic()<deadline:
                data+=sock.recv(8192)
                if len(data)>65536: raise RuntimeError('Oversized TCP feedback')
                while b'\n' in data:
                    line,data=data.split(b'\n',1); doc=json.loads(line)
                    if doc.get('state')!='current_arm_state': continue
                    arm=doc['arm_state']; q=np.deg2rad(np.array(arm['joint'],float)/1000)
                    if np.any(np.asarray(arm.get('err',[0]))!=0): raise RuntimeError('Controller reports error')
                    if np.max(abs(q-self.q()))>np.deg2rad(.5): raise RuntimeError('TCP/ROS joint disagreement')
                    self.event('tcp_ros_match',joint_deg=np.rad2deg(q).tolist()); return
        raise RuntimeError('TCP feedback timeout')

    def preflight(self):
        self.spin(2)
        if os.environ.get('REALMAN_ENV_PROFILE')!='hardware' or os.environ.get('ROS_DOMAIN_ID')=='86':
            raise RuntimeError('Requires hardware environment, isolated from simulation')
        if 'rm_control' in self.node.get_node_names():
            raise RuntimeError('rm_control is CAN-FD; stop old stack, restart with allow_execution=false')
        params=self.param(['robot_description','robot_description_semantic','use_sim_time'])
        if params[2].bool_value: raise RuntimeError('MoveIt is using simulation clock')
        self.model_xml=params[0].string_value; self.semantic=params[1].string_value
        xml=ET.fromstring(self.model_xml)
        if xml.find("link[@name='camera_link']/collision") is None:
            raise RuntimeError('MoveIt camera collision geometry missing; rebuild/restart')
        gripper=[j for j in xml.findall('joint') if j.find('child').get('link').startswith('ctag2f120_')]
        if not gripper or any(j.get('type')!='fixed' for j in gripper):
            raise RuntimeError('Requires frozen gripper with collision geometry')
        if not any(l.get('name','').startswith('ctag2f120_') and l.find('collision') is not None for l in xml.findall('link')):
            raise RuntimeError('Gripper collision geometry missing')
        self.lower=[];self.upper=[]
        for name in NAMES:
            lim=xml.find(f"joint[@name='{name}']/limit")
            self.lower.append(float(lim.get('lower')));self.upper.append(float(lim.get('upper')))
        bounds=self.param([f'robot_description_planning.joint_limits.{name}.{key}'
                           for name in NAMES for key in ('min_position','max_position')])
        for i in range(6):
            if bounds[2*i].type==3: self.lower[i]=max(self.lower[i],bounds[2*i].double_value)
            if bounds[2*i+1].type==3: self.upper[i]=min(self.upper[i],bounds[2*i+1].double_value)
        self.model_signature=digest([self.model_xml,self.semantic])
        self.model_share=Path(get_package_share_directory('rm_description'))
        manifest=json.loads((self.model_share/'config/model_manifest.json').read_text())
        self.model_version=manifest['version']
        self.model_urdf=self.model_share/manifest['calibrated_urdf']
        if hashlib.sha256(self.model_urdf.read_bytes()).hexdigest()!=manifest['asset_sha256'][manifest['calibrated_urdf']]:
            raise RuntimeError('Unified calibrated model checksum mismatch')
        self.home=self.q(); self.tcp_check()
        # align 在此只提供基座到 Link6 的候选位姿，不发布运动。
        if not self.align_set_params.wait_for_service(timeout_sec=3): raise RuntimeError('align_node not started')
        req=SetParameters.Request(parameters=[Parameter('plan_execute',value=False).to_parameter_msg(),
            Parameter('plan_discrete_wrist',value=False).to_parameter_msg(),
            Parameter('plan_discrete_camera_roll',value=getattr(self.args, 'discrete_wrist', True)).to_parameter_msg()])
        if not all(r.successful for r in self._await(self.align_set_params.call_async(req)).results):
            raise RuntimeError('Cannot disable align execution')
        self.scene_hash=self.scene_signature()
        self.check_path([self.home])
        self.home_record=self.capture('home_start')
        self.event('preflight_pass',model_sha256=self.model_signature,scene_sha256=self.scene_hash,
                   model_version=self.model_version,model_urdf=str(self.model_urdf),
                   home_rad=self.home.tolist(),speed_percent=self.args.speed_percent,
                   margin_deg=5,collision_check='MoveIt nominal model; no perturbation envelope')

    def prepare_targets(self):
        """用本轮 Home 的 RGB 和图像时刻 TF 识别目标，避免切点后目标出画。"""
        import cv2
        image=cv2.imread(str(self.output/'001_home_start_rgb.png'))
        data=self.home_record
        K=np.array(data['camera_info']['k']).reshape(3,3);D=np.array(data['camera_info']['d'])
        T_lc=self.link_camera_transform()
        self.tcp_camera=T_lc
        snapshot=dict(frame=data['frame'],image_stamp_s=data['image_stamp_s'],
            T_base_camera=(np.array(data['base_link_to_Link6_at_image'])@T_lc).tolist(),
            T_Link6_camera=T_lc.tolist(),targets={})
        for mid in self.args.targets:
            found=targets.detect(image,K,D,'aruco',aruco=('DICT_4X4_50',mid,.05))
            if found is not None:
                snapshot['targets'][str(mid)]={k:(v.tolist() if isinstance(v,np.ndarray) else v)
                    for k,v in found.items()}
        path=self.output/'target_snapshot.json'
        path.write_text(json.dumps(snapshot,ensure_ascii=False,indent=2))
        req=SetParameters.Request(parameters=[Parameter('plan_snapshot_file',value=str(path.resolve())).to_parameter_msg(),
            Parameter('plan_model_file',value=str(self.model_urdf)).to_parameter_msg()])
        changed=self._await(self.align_set_params.call_async(req))
        if not all(r.successful for r in changed.results):raise RuntimeError('Unable to select current-session visual snapshot')
        self.event('targets_observed',visible_ids=list(snapshot['targets']),source='this_run_home_rgb')

    def check_path(self,path):
        # 本地检查关节限位5°余量，模型碰撞由 MoveIt 规划器处理。
        for q in path:
            if np.any(q<np.asarray(self.lower)+MARGIN) or np.any(q>np.asarray(self.upper)-MARGIN):
                raise RuntimeError('Path enters five-degree joint-limit margin')
        return 0

    def plan(self,start,goal,label):
        req=GetMotionPlan.Request(); r=req.motion_plan_request
        r.group_name='rm_group';r.start_state=state(start)
        r.pipeline_id='ompl';r.planner_id=self.args.planner_id
        r.allowed_planning_time=self.args.planning_time;r.num_planning_attempts=1
        r.max_velocity_scaling_factor=self.args.speed_percent/100
        r.max_acceleration_scaling_factor=self.args.speed_percent/100
        r.path_constraints=Constraints(joint_constraints=[
            JointConstraint(joint_name=name,position=float((lo+hi)/2),
                tolerance_above=float((hi-lo)/2-MARGIN),
                tolerance_below=float((hi-lo)/2-MARGIN),weight=1.)
            for name,lo,hi in zip(NAMES,self.lower,self.upper)])
        r.goal_constraints=[Constraints(joint_constraints=[
            JointConstraint(joint_name=name,position=float(q),tolerance_above=.001,
                            tolerance_below=.001,weight=1.) for name,q in zip(NAMES,goal)])]
        plan_started=time.monotonic()
        result=self.call('plan',req,40).motion_plan_response
        planning_wall_s=time.monotonic()-plan_started
        if result.error_code.val!=1: raise RuntimeError(f'{label}: MoveIt error {result.error_code.val}')
        traj=result.trajectory.joint_trajectory
        if not traj.points: raise RuntimeError(label+': empty MoveIt path')
        points=[ordered_joint_positions(traj.joint_names,p.positions,NAMES) for p in traj.points]
        if np.max(abs(points[-1]-goal))>.002: raise RuntimeError('Planner returned wrong goal')
        self.check_path(points)
        path=turning_points(start,points,NAMES)
        self.previews.append(result.trajectory)
        item=dict(label=label,goal_rad=goal.tolist(),path_rad=[p.tolist() for p in path],
                  collision_checks=0,collision_validation='MoveIt planning',planner_id=self.args.planner_id,
                  planning_wall_s=planning_wall_s,moveit_waypoints=len(points),moveit_trajectory=message_to_ordereddict(result.trajectory))
        self.route.append(item)
        self.save_progress()
        self.event('segment_planned',label=label,planning_wall_s=planning_wall_s,moveit_points=len(points),
                   movej_commands=len(path)-1,collision_validation='MoveIt')
        return points[-1]

    def save_progress(self):
        (self.output/'route_progress.json').write_text(json.dumps(dict(status='partial_not_executable',
            route=self.route,home_rad=self.home.tolist(),speed_percent=self.args.speed_percent),
            ensure_ascii=False,indent=2))

    def publish_markers(self, active=None):
        markers=[]
        for index,item in enumerate(self.route):
            req=GetPositionFK.Request(robot_state=state(item['goal_rad']),fk_link_names=['Link6'])
            req.header.frame_id='base_link'
            result=self.call('fk',req)
            if result.error_code.val!=1: raise RuntimeError('Goal FK unavailable')
            marker=Marker();marker.header.frame_id='base_link';marker.ns='inspection_targets';marker.id=index
            marker.type=Marker.ARROW;marker.action=Marker.ADD;marker.pose=result.pose_stamped[0].pose
            marker.scale.x=.08;marker.scale.y=.012;marker.scale.z=.012
            marker.color.a=1.;marker.color.r=1. if item['label']==active else .1;marker.color.g=.8
            markers.append(marker)
            text=Marker();text.header.frame_id='base_link';text.ns='inspection_labels';text.id=index
            text.type=Marker.TEXT_VIEW_FACING;text.action=Marker.ADD;text.pose=result.pose_stamped[0].pose
            text.pose.position.z+=.06;text.scale.z=.025;text.color.a=1.;text.color.r=1.;text.color.g=1.
            text.text=f"{index+1}: {item['label']}";markers.append(text)
            if 'candidate' in item:
                target=Marker();target.header.frame_id='base_link';target.ns='marker_centers';target.id=index
                target.type=Marker.SPHERE;target.action=Marker.ADD;target.pose.orientation.w=1.
                target.pose.position.x,target.pose.position.y,target.pose.position.z=map(float,item['candidate']['marker'])
                target.scale.x=target.scale.y=target.scale.z=.025
                target.color.a=1.;target.color.b=1.;markers.append(target)
        array=MarkerArray(markers=markers)
        self.marker_pub.publish(array)
        (self.output/'preview_markers.json').write_text(json.dumps(message_to_ordereddict(array)))

    def preview(self):
        q=self.home.copy()
        for mid in self.args.targets:
            self.event('selecting_view',target_id=mid)
            self.plan_marker_view(mid)
            rec=json.loads((self.output/f'plan_best_pose_id_{mid}.json').read_text())['candidate']
            self.validate_candidate_pose(rec)
            goal=ordered_joint_positions(NAMES,rec['joints'],NAMES)
            q=self.plan(q,goal,f'id_{mid}')
            self.route[-1]['target_id']=mid;self.route[-1]['candidate']=rec
            self.save_progress()
            q=self.plan(goal,self.home,f'home_after_id_{mid}')
        self.finalize_preview()

    def finalize_preview(self):
        if self.scene_signature()!=self.scene_hash: raise RuntimeError('Planning scene changed during preview')
        if np.max(abs(self.q()-self.home))>np.deg2rad(.2): raise RuntimeError('Arm moved during preview')
        doc=dict(status='preview_ready',route=self.route,home_rad=self.home.tolist(),
                 provenance=getattr(self,'preview_provenance','live_visual_candidates'),
                 model_sha256=self.model_signature,scene_sha256=self.scene_hash,
                 speed_percent=self.args.speed_percent,control='official_MoveJ_at_joint_path_turns',
                 validation='MoveIt model collision checks and 5deg limit margin; no perturbation envelope')
        self.display=DisplayTrajectory(model_id=ET.fromstring(self.model_xml).get('name'),
            trajectory_start=state(self.home),trajectory=self.previews)
        doc['display_trajectory']=message_to_ordereddict(self.display)
        (self.output/'preview.json').write_text(json.dumps(doc,ensure_ascii=False,indent=2))
        self.publish_markers()
        import subprocess
        subprocess.run(['/usr/bin/python3',str(ROOT/'scripts/plot_hardware_inspection_preview.py'),
                        str(self.output/'preview.json')],check=True)
        self.event('overview_saved',image=str(self.output/'route_preview.png'))
        self.event('full_preview_ready',targets=self.args.targets,output=str(self.output))

    def motion_ready(self):
        self.q()
        for value,label in ((self.enabled,'enabled'),(self.errors,'errors')):
            if value is None or time.monotonic()-value[0]>.5 or len(value[1])!=6:
                raise RuntimeError('Missing/stale '+label+' feedback')
        if not all(self.enabled[1]) or any(self.errors[1]): raise RuntimeError('Disabled axis or joint error')
        if self.node.count_subscribers('/rm_driver/movej_cmd')!=1:
            raise RuntimeError('MoveJ must have one driver subscriber')
        if self.node.count_publishers('/rm_driver/movej_cmd')!=1:
            raise RuntimeError('Competing MoveJ publisher; restart align in blocked-command mode')
        if self.node.count_publishers('/rm_driver/movej_canfd_cmd'):
            raise RuntimeError('Active CAN-FD publisher detected')

    def move(self,target):
        self.motion_ready()
        before=self.q()
        sent=time.monotonic();self.ack=None
        self.in_flight=True
        self.command.publish(Movej(joint=list(map(float,target)),speed=self.args.speed_percent,
                                   block=False,trajectory_connect=0,dof=6))
        self.commands_sent+=1
        self.event('movej_sent',q_rad=target.tolist(),speed_percent=self.args.speed_percent)
        stable=None
        # MoveJ 的加减速由控制器决定；保留90秒下限和名义时长倍率，避免慢速误超时。
        nominal=float(np.max(abs(target-before)/(VELOCITY_CAPS*self.args.speed_percent/100)))
        timeout=max(90.,nominal*4.+30.)
        while time.monotonic()-sent<timeout:
            self.spin(.04);self.motion_ready()
            if self.ack is not None and self.ack[0]>=sent and not self.ack[1]:
                raise RuntimeError('MoveJ rejected')
            actual=self.q()
            if np.max(abs(actual-target))<np.deg2rad(.1):
                stable=stable or time.monotonic()
                if time.monotonic()-stable>=.12 and self.ack and self.ack[0]>=sent:
                    self.in_flight=False;self.event('arrived',q_rad=actual.tolist());return
            else: stable=None
        raise RuntimeError('MoveJ readback arrival timeout')

    def wait_for_approval(self):
        print('输入 EXECUTE 允许本轮巡检；输入 q 取消。输入不匹配可重试。',flush=True)
        while rclpy.ok():
            self.spin(.1)
            if select.select([sys.stdin],[],[],0)[0]:
                line=sys.stdin.readline()
                if not line or line.strip().upper() in ('Q','QUIT','CANCEL'):
                    raise ExecutionCancelled('Operator cancelled execution')
                if line.strip().upper()=='EXECUTE': return
                print('输入未匹配，尚未授权运动；请输入 EXECUTE，或 q 取消。',flush=True)
        raise ExecutionCancelled('ROS stopped before execution approval')

    def approve(self,previewed=False):
        if previewed: print(f'路径概览: {self.output}/route_preview.png',flush=True)
        self.wait_for_approval()
        if np.max(abs(self.q()-self.home))>np.deg2rad(.2): raise RuntimeError('Start changed since preview; rerun preview')
        if digest([x.string_value for x in self.param(['robot_description','robot_description_semantic'])])!=self.model_signature:
            raise RuntimeError('MoveIt model changed')
        if self.scene_signature()!=self.scene_hash: raise RuntimeError('Scene changed since preview')
        self.tcp_check()
        self.command=self.node.create_publisher(Movej,'/rm_driver/movej_cmd',10)
        self.stop=self.node.create_publisher(Empty,'/rm_driver/move_stop_cmd',10)
        self.spin(1);self.motion_ready()
        self.execution_authorized=True
    def execute_item(self,item,index):
        self.publish_markers(item['label'])
        self.event('executing_target',label=item['label'],target_id=item.get('target_id'))
        if self.scene_signature()!=self.scene_hash: raise RuntimeError('Scene changed; repreview required')
        segment=DisplayTrajectory(model_id=ET.fromstring(self.model_xml).get('name'),
            trajectory_start=state(self.q()),trajectory=[self.previews[index]])
        self.preview_pub.publish(segment)
        for target in item['path_rad'][1:]: self.move(np.array(target))
        self.spin(.6)
        mid=item.get('target_id')
        if mid is not None and getattr(self.args, 'discrete_wrist', True):
            actual = self.q()
            expected = np.asarray(item['candidate']['joints'], dtype=float)
            if np.max(np.abs(actual - expected)) > np.deg2rad(1.0):
                raise RuntimeError('Arm feedback is outside the discrete camera-roll tolerance')
            self.event('capture_camera_roll_feedback', target_id=mid,
                       actual_joints_rad=actual.tolist(), target_joints_rad=expected.tolist(),
                       camera_roll_deg=item['candidate'].get('camera_roll_deg'))
        # 到点仅保存观测和同步信息；作业阶段不评价采集质量。
        try:
            data=self.capture(item['label'],mid,require_marker=False,
                              view_tier=item.get('candidate'))
            row=dict(label=item['label'],status='saved',files=data.get('files',{}),
                     collection_issues=data.get('collection_issues',[]))
            self.event('capture_complete',**row)
        except Exception as exc:
            row=dict(label=item['label'],status='capture_failed',reason=repr(exc))
            self.event('capture_warning',**row)
        self.target_results.append(row)

    def return_home_after_error(self, reason):
        """异常后尽力回 Home；只有真实关节回读到位才记成功。"""
        if not self.execution_authorized:
            return False
        self.home_return_attempted = True
        self.event('home_return_started', reason=reason)
        try:
            if self.in_flight and self.stop is not None:
                self.stop.publish(Empty()); self.spin(.5); self.in_flight=False
            if self.command is None:
                raise RuntimeError('MoveJ publisher was not initialized')
            current=self.q()
            if np.max(abs(current-self.home)) <= np.deg2rad(.2):
                self.home_return_status='already_home'
                self.event('home_return_succeeded', status=self.home_return_status)
                return True
            self.plan(current, self.home, 'home_return_after_error')
            path=self.route[-1]['path_rad']
            for target in path[1:]: self.move(np.asarray(target, dtype=float))
            actual=self.q()
            if np.max(abs(actual-self.home)) > np.deg2rad(.2):
                raise RuntimeError('Home readback differs by more than 0.2 deg')
            self.home_return_status='succeeded'
            self.event('home_return_succeeded', status=self.home_return_status)
            return True
        except Exception as exc:
            self.home_return_status='failed'
            self.event('home_return_failed', reason=repr(exc))
            return False

    def approve_and_execute(self):
        self.approve(previewed=True)
        for index,item in enumerate(self.route):self.execute_item(item,index)
        self.home_return_attempted=True; self.home_return_status='succeeded'
        self.event('inspection_complete',targets=self.args.targets,captures=self.target_results)

    def run_automatic(self):
        self.approve()
        for mid in self.args.targets:
            self.event('selecting_view',target_id=mid)
            # 选点或规划未解出属于单目标失败；尚未运动时可继续其余码。
            try:
                self.plan_marker_view(mid)
                rec=json.loads((self.output/f'plan_best_pose_id_{mid}.json').read_text())['candidate']
                self.validate_candidate_pose(rec)
                self.plan(self.q(),ordered_joint_positions(NAMES,rec['joints'],NAMES),f'id_{mid}')
            except Exception as exc:
                row=dict(label=f'id_{mid}',status='not_planned',reason=repr(exc))
                self.target_results.append(row);self.event('target_skipped',**row)
                continue
            item=self.route[-1];item['target_id']=mid;item['candidate']=rec
            self.save_progress()
            # 运动故障必须向外传播，交给异常回 Home；不能伪装为拍摄警告。
            self.execute_item(item,len(self.route)-1)
            self.last_view_candidate=rec
            self.plan(self.q(),self.home,f'home_after_id_{mid}')
            self.execute_item(self.route[-1],len(self.route)-1)
        self.home_return_attempted=True
        self.home_return_status='succeeded' if np.max(abs(self.q()-self.home))<=np.deg2rad(.2) else 'failed'
        self.event('inspection_complete',targets=self.args.targets,captures=self.target_results)



def main(argv=None, discrete_wrist=True):
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--targets',type=int,nargs='+',default=[0,2,8,15])
    p.add_argument('--speed-percent',type=int,default=15)
    p.add_argument('--planner-id',default=planning_defaults()['planner_id'])
    p.add_argument('--planning-time',type=float,default=planning_defaults().get('planning_time_s',2.))
    p.add_argument('--arm-ip',default='192.168.124.18')
    mode=p.add_mutually_exclusive_group()
    mode.add_argument('--preview',action='store_true',help='test only: save one full-route overview, no motion')
    mode.add_argument('--execute',action='store_true',help='normal flow (default); requires explicit EXECUTE')
    p.add_argument('--preview-seconds',type=float,default=0)
    args=p.parse_args(argv);args.execute=not args.preview;args.discrete_wrist=discrete_wrist;validate_speed(args.speed_percent)
    if args.planning_time<=0:p.error('planning-time must be positive')
    if len(set(args.targets))!=len(args.targets): p.error('Duplicate target IDs')
    if args.execute and not sys.stdin.isatty(): p.error('Execution requires interactive terminal')
    args.output.mkdir(parents=True,exist_ok=False)
    rclpy.init(args=[],signal_handler_options=SignalHandlerOptions.NO)
    def interrupted(signum,frame):raise KeyboardInterrupt(f'signal {signum}')
    signal.signal(signal.SIGINT,interrupted);signal.signal(signal.SIGTERM,interrupted)
    app=None;status='failed';reason=''
    try:
        app=HardwareAutoInspectionV2(args);app.preflight();app.prepare_targets()
        if args.execute:
            app.run_automatic()
            status='completed_with_collection_errors' if any(r.get('status')!='saved' for r in app.target_results) else 'completed'
        else:
            app.preview()
            app.spin(args.preview_seconds);status='preview_only'
        return 0
    except ExecutionCancelled as exc:
        status='cancelled'; reason=str(exc)
        if app: app.event('execution_cancelled',reason=reason)
        return 0
    except (Exception,KeyboardInterrupt) as exc:
        reason=repr(exc)
        if app:
            app.flow_error=reason
            if app.in_flight and app.stop is not None:
                # 日志或磁盘异常不能阻止发送停止请求。
                try:
                    app.stop.publish(Empty());app.spin(.5)
                except Exception as stop_error: print(f'Stop request/check failed: {stop_error}',file=sys.stderr)
            if args.execute and app.execution_authorized:
                app.return_home_after_error(reason)
            try: app.event('abort',reason=reason,in_flight=app.in_flight,
                           stop_requested=app.in_flight and app.stop is not None)
            except Exception: print(reason,file=sys.stderr)
        else: print(reason,file=sys.stderr)
        return 1
    finally:
        if app and args.execute and app.flow_error and app.home_return_status == 'failed':
            status='failed_home_return'
        (args.output/'summary.json').write_text(json.dumps(dict(status=status,reason=reason,
            execution_requested=args.execute,
            camera_roll_mode='optical_axis_local_discrete' if args.discrete_wrist else 'continuous',
            motion_commands_sent=app.commands_sent if app else 0,
            execution_authorized=app.execution_authorized if app else False,
            captures=app.target_results if app else [],
            flow_error=app.flow_error if app else None,
            home_return_attempted=app.home_return_attempted if app else False,
            home_return_status=app.home_return_status if app else 'not_attempted',
            quality_evaluation='not_performed',
            output=str(args.output)),ensure_ascii=False,indent=2))
        if app:
            try:
                req=SetParameters.Request(parameters=[Parameter('plan_snapshot_file',value='').to_parameter_msg(),
            Parameter('plan_discrete_wrist',value=False).to_parameter_msg(),
            Parameter('plan_discrete_camera_roll',value=False).to_parameter_msg(),
            Parameter('plan_model_file',value=str(get_package_share_directory('rm_description')+'/urdf/rm65b.urdf')).to_parameter_msg()])
                app._await(app.align_set_params.call_async(req),timeout=2.)
            except Exception: pass
            app.events.close();app.node.destroy_node()
        rclpy.shutdown()
if __name__=='__main__': sys.exit(main())
