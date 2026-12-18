#!/usr/bin/env python3
"""图像驱动自动巡检，仅仿真域86；不读取场景真值。

流程为 Home、扫描、视觉选点、执行、拍照、回 Home；使用实时 RGB-D 和图像时刻 TF。
选点几何与 align 共用，执行走 MoveIt 或仿真 MoveJ，真实仿真反馈用于到位验收。
"""
import argparse
from collections import deque
import csv
import hashlib
import json
import os
from pathlib import Path
import sys
import time

import cv2
import numpy as np
from scipy.spatial.transform import Rotation
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import Image, CameraInfo, JointState
from std_msgs.msg import String, Bool, Empty
from visualization_msgs.msg import Marker, MarkerArray
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.msg import (RobotState, Constraints, JointConstraint,
    PositionConstraint, OrientationConstraint, CollisionObject)
from moveit_msgs.srv import (GetPositionFK, GetPositionIK, GetMotionPlan,
    GetStateValidity, ApplyPlanningScene)
from shape_msgs.msg import SolidPrimitive
from rm_ros_interfaces.msg import Movej
from tf2_ros import Buffer, TransformListener
from rcl_interfaces.srv import GetParameters
from simulation_profile import IMAGE_SYNC, PROFILE, PROFILE_PATH, SIM_HOME
from recorded_depth import add_depth_recording_argument, finish_depth_recording
from inspection_core.joint_seed_metrics import symmetric_limit_margin_array
from inspection_core.mobile_geometry import pose_errors
from inspection_core.perception_geometry import square_marker_object_points

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src/inspection_pkg'), str(ROOT/'scripts/reachability')]
from inspection_pkg.capture_artifacts import save_capture_images
from inspection_core.viewpoints import candidate_tiers, marker_axes

NAMES = [f'joint{i}' for i in range(1, 7)]
LIMITS = np.array([3.1, 2.268, 2.355, 3.1, 2.233, 6.28])
MODES = ('moveit_direct', 'map_moveit', 'legacy_movej', 'map_movej')
POS_TOL, ANG_TOL = .001, np.deg2rad(.5)


def plain(x):
    if isinstance(x, np.ndarray): return x.tolist()
    if isinstance(x, np.generic): return x.item()
    if isinstance(x, Path): return str(x)
    raise TypeError(type(x).__name__)


def matrix(t):
    m = np.eye(4)
    m[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
    m[:3, :3] = Rotation.from_quat([t.rotation.x,t.rotation.y,t.rotation.z,t.rotation.w]).as_matrix()
    return m


def pose(T):
    p = Pose()
    p.position.x,p.position.y,p.position.z = map(float,T[:3,3])
    p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w = map(float,Rotation.from_matrix(T[:3,:3]).as_quat())
    return p


def robot_state(q):
    s = RobotState(is_diff=True)
    s.joint_state = JointState(name=NAMES, position=list(map(float,q)))
    return s


def errors(actual, target):
    # 兼容旧调用名，变换误差的纯计算由共用核心维护。
    return pose_errors(actual, target)


class Inspection:
    def __init__(self, args):
        self.args = args
        if os.environ.get('REALMAN_ENV_PROFILE') != 'simulation' or os.environ.get('ROS_DOMAIN_ID') != '86':
            raise RuntimeError('Requires isolated simulation profile/domain 86')
        self.out = args.output.resolve()
        self.out.mkdir(parents=True, exist_ok=False)
        self.node = rclpy.create_node('automatic_visual_inspection', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.tf = Buffer(cache_time=Duration(seconds=30))
        self.listener = TransformListener(self.tf,self.node)
        self.bridge = CvBridge()
        self.rgb = deque(maxlen=15); self.depth = deque(maxlen=30); self.js = deque(maxlen=1000)
        self.info = None; self.js_wall = 0.; self.movej_ack = None
        for typ,topic,cb in [(Image,'/camera/color/image_raw',self.rgb.append),
            (Image,'/camera/aligned_depth_to_color/image_raw',self.depth.append),
            (CameraInfo,'/camera/color/camera_info',self.on_info),
            (JointState,'/joint_states',self.on_joints)]:
            self.node.create_subscription(typ,topic,cb,qos_profile_sensor_data)
        self.node.create_subscription(Bool,'/rm_driver/movej_result',self.on_ack,10)
        self.movej = self.node.create_publisher(Movej,'/rm_driver/movej_cmd',10)
        self.stop = self.node.create_publisher(Empty,'/rm_driver/move_stop_cmd',10)
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status = self.node.create_publisher(String,'/inspection/task/state',qos)
        self.viz = self.node.create_publisher(MarkerArray,'/inspection/task/markers',qos)
        self.annotated = self.node.create_publisher(Image,'/inspection/task/annotated',10)
        self.goal = self.node.create_publisher(PoseStamped,'/inspection/task/viewpoint',qos)
        self.clients = {name:self.node.create_client(typ,topic) for name,typ,topic in [
            ('ik',GetPositionIK,'/compute_ik'),('fk',GetPositionFK,'/compute_fk'),
            ('plan',GetMotionPlan,'/plan_kinematic_path'),('valid',GetStateValidity,'/check_state_validity'),
            ('scene',ApplyPlanningScene,'/apply_planning_scene')]}
        self.execute = ActionClient(self.node,ExecuteTrajectory,'/execute_trajectory')
        for c in self.clients.values():
            if not c.wait_for_service(timeout_sec=30): raise RuntimeError(c.srv_name+' unavailable')
        cli = self.node.create_client(GetParameters,'/move_group/get_parameters')
        if not cli.wait_for_service(timeout_sec=10): raise RuntimeError('MoveIt parameters unavailable')
        values = self.call(cli,GetParameters.Request(names=['use_sim_time','robot_description']),10).values
        if not values[0].bool_value: raise RuntimeError('MoveIt must use simulated time')
        if {'rm_driver','rm_control'} & set(self.node.get_node_names()): raise RuntimeError('Hardware nodes found')
        self.until(lambda: 'deployed_sim_bridge' in self.node.get_node_names(),30)
        if not self.execute.wait_for_server(timeout_sec=10): raise RuntimeError('ExecuteTrajectory absent')
        import xml.etree.ElementTree as ET
        xml=ET.fromstring(values[1].string_value)
        j=xml.find("joint[@name='joint6']/origin")
        if abs(float(j.get('xyz').split()[1])+.1668000072)>1e-8: raise RuntimeError('Unexpected d6')
        self.robot_xml = xml
        self.robot_model_sha256 = hashlib.sha256(ET.tostring(xml, encoding='unicode').encode()).hexdigest()
        self.home = np.array(SIM_HOME, dtype=float)
        if np.any(np.abs(self.home) > LIMITS):
            raise ValueError('仿真 Home 姿态超出关节限位')
        self.known = {}; self.progress = {}; self.rows = []; self.mode = None; self.stats = {}; self.map = None
        self.motion_seq=0
        self.reset_stats()
        from model import RM65Model
        self.map_data=getattr(args, 'map_data', ROOT/'data/reachability/rm65-controller-d455-f120-20261115')
        self.map_config=json.loads((ROOT/'config/reachability/controller_rm65_1p5m.json').read_text())
        self.model=RM65Model(self.map_config)
        if any(m.startswith('map_') for m in args.modes): self.load_map()
        (self.out/'session.json').write_text(json.dumps(dict(args=vars(args),
            simulation_profile=dict(PROFILE, source=str(PROFILE_PATH.relative_to(ROOT))),
            task_inputs='live rendered RGB + registered depth + CameraInfo + image-time TF/joints; no scene truth',
            execution='simulation only', tolerances=dict(position_m=POS_TOL,angle_rad=ANG_TOL),
            legacy='sequence/geometry reused; CANFD return replaced by simulation MoveJ; no hardware timing equivalence'),default=plain,indent=2)+'\n')

    def on_info(self,m): self.info=m
    def on_joints(self,m):
        self.js.append(m);self.js_wall=time.monotonic()
        # 仿真实际反馈用于测量执行行程，不以计划轨迹代替执行。
        if getattr(self,'record_feedback',False) and all(n in m.name for n in NAMES):
            self.feedback_log.append((m.header.stamp.sec+m.header.stamp.nanosec*1e-9,
                [m.position[m.name.index(n)] for n in NAMES]))
    def on_ack(self,m): self.movej_ack=m.data
    def spin(self,seconds=.2):
        end=time.monotonic()+seconds
        end=min(end, getattr(self, 'recovery_deadline', float('inf')))
        while time.monotonic()<end: rclpy.spin_once(self.node,timeout_sec=.02)
    def until(self,cond,timeout=30):
        deadline=time.monotonic()+timeout
        deadline=min(deadline, getattr(self, 'recovery_deadline', float('inf')))
        while not cond() and time.monotonic()<deadline: rclpy.spin_once(self.node,timeout_sec=.02)
        if time.monotonic() >= getattr(self, 'recovery_deadline', float('inf')):
            raise RuntimeError('visual_recovery_deadline')
        if not cond(): raise RuntimeError('feedback/service timeout')
    def call(self,cli,req,timeout=10):
        f=cli.call_async(req)
        self.until(f.done,timeout)
        return f.result()
    def q(self):
        self.until(lambda: bool(self.js) and time.monotonic()-self.js_wall<.5,5)
        m=self.js[-1]
        return np.array([m.position[m.name.index(n)] for n in NAMES])
    def fk(self,q):
        r=GetPositionFK.Request();r.header.frame_id='base_link';r.fk_link_names=['Link6'];r.robot_state=robot_state(q)
        res=self.call(self.clients['fk'],r)
        if res.error_code.val!=1: raise RuntimeError('FK service failed')
        p=res.pose_stamped[0].pose
        T=np.eye(4);T[:3,3]=[p.position.x,p.position.y,p.position.z]
        T[:3,:3]=Rotation.from_quat([p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w]).as_matrix()
        return T
    def valid(self,q):
        if not np.isfinite(q).all() or np.any(np.abs(q)>LIMITS): return False
        r=GetStateValidity.Request(robot_state=robot_state(q),group_name='rm_group')
        self.stats['collision_checks']+=1
        return self.call(self.clients['valid'],r).valid
    def reset_stats(self):
        self.stats=dict(candidate_count=0,map_queries=0,map_hits=0,map_seeds=0,ik_calls=0,
            map_requests=0,map_seed_cache_hits=0,planning_calls=0,collision_checks=0,
            analytic_exclusions=0,map_ms=0.,ik_ms=0.,planning_ms=0.,execution_ms=0.)

    def load_map(self):
        from model import RM65Model, digest
        from maps import MapQuery
        from run import read_raw
        cfg=json.loads((ROOT/'config/reachability/controller_rm65_1p5m.json').read_text())
        data=Path(self.map_data)
        manifest=json.loads((data/'manifest.json').read_text())
        if manifest['config'] != {k:v for k,v in cfg.items() if k != 'samples'}:
            raise RuntimeError('地图配置与统一模型不一致；用原始关节样本replay到新目录后重建索引')
        proof={p:(ROOT/p).is_file() and digest(ROOT/p)==h
               for p,h in manifest['model']['source_hashes'].items()}
        if not all(proof.values()):
            raise RuntimeError('地图模型/限位/附件散列已变化；须重算，不可沿用旧碰撞标签')
        model=RM65Model(cfg)
        # 将地图模型与运行中的 MoveIt 实际关节链核对，不能仅凭版本标签。
        for j in model.xml.findall('joint'):
            if j.get('name') not in NAMES:
                continue
            active=self.robot_xml.find("joint[@name='%s']"%j.get('name'))
            for tag in ('origin','axis'):
                for attr,value in j.find(tag).attrib.items():
                    if not np.allclose(np.fromstring(value,sep=' '),np.fromstring(active.find(tag).get(attr),sep=' '),atol=1e-9):
                        raise RuntimeError('MoveIt/map chain differs')
        t=time.perf_counter();raw=read_raw(data)
        stats=json.loads((data/'index_stats.json').read_text())
        if stats['samples']!=len(raw['q']) or stats['fingerprint']!=manifest['fingerprint']:
            raise RuntimeError('Index sample count/provenance mismatch')
        with np.load(data/'rm4d.npz',allow_pickle=False) as index:
            if str(index['fingerprint'])!=manifest['fingerprint']: raise RuntimeError('Index fingerprint')
            self.map=MapQuery(index,raw['q'],raw['pose'],cfg,'rm4d',model)
        (self.out/'map_provenance.json').write_text(json.dumps(dict(source_fingerprint=manifest['fingerprint'],
            model_scope='当前固定RM65+D455+标准F120，基座到法兰地图',
            verified_inputs=proof,raw_checksums_verified=True,index_fingerprint_verified=True,
            index_sha256=digest(data/'rm4d.npz'),
            load_s=time.perf_counter()-t,approximate_rm4d=True),indent=2)+'\n')

    def event(self,phase,mid=None,**kw):
        if mid is not None: self.progress[mid]=phase
        obj=dict(mode=self.mode,phase=phase,id=mid,wall_time_s=time.time(),**kw)
        line=json.dumps(obj,default=plain,ensure_ascii=False)
        with (self.out/'events.jsonl').open('a') as f: f.write(line+'\n')
        print(line,flush=True)
        # 中断后仍保存原始失败原因，避免在已关闭的 ROS 上下文中发布状态。
        if not rclpy.ok(context=self.node.context):
            return
        self.status.publish(String(data=line))
        markers=[Marker(action=Marker.DELETEALL)]
        for i,(key,obs) in enumerate(sorted(self.known.items())):
            m=Marker();m.header.frame_id='base_link';m.ns='detected';m.id=i;m.type=Marker.SPHERE;m.action=Marker.ADD
            m.pose.position.x,m.pose.position.y,m.pose.position.z=map(float,obs['T'][:3,3]);m.pose.orientation.w=1.
            m.scale.x=m.scale.y=m.scale.z=.035;m.color.a=1.
            status=self.progress.get(key,'pending')
            m.color.r,m.color.g,m.color.b=((1.,.2,.1) if status=='target_failed' else
                (.1,1.,.2) if status=='photo_saved' else
                (1.,.6,0.) if key==mid else (.1,.7,.9))
            markers.append(m)
            text=Marker();text.header=m.header;text.ns='labels';text.id=i;text.type=Marker.TEXT_VIEW_FACING
            text.pose=pose(obs['T']);text.pose.position.z+=.06;text.scale.z=.04;text.color.a=1.;text.color.r=text.color.g=text.color.b=1.
            text.text=f'ID {key} '+status;markers.append(text)
        banner=Marker();banner.header.frame_id='base_link';banner.ns='task';banner.id=0;banner.type=Marker.TEXT_VIEW_FACING
        banner.pose.position.z=1.35;banner.pose.orientation.w=1.;banner.scale.z=.055
        banner.color.r=banner.color.g=banner.color.b=banner.color.a=1.
        remaining=[i for i in sorted(self.known) if i!=mid and self.progress.get(i,'pending') not in ('photo_saved','target_failed')]
        banner.text=f'{self.mode} | current {mid} | {phase}\nnext: {remaining[0] if remaining else "Home"}'
        markers.append(banner)
        if 'camera' in kw:
            m=Marker();m.header.frame_id='base_link';m.ns='chosen_view';m.id=0;m.type=Marker.ARROW
            T=np.array(kw['camera']);a=np.eye(4);a[:3,:3]=T[:3,:3]@Rotation.from_euler('y',-90,degrees=True).as_matrix();a[:3,3]=T[:3,3]
            m.pose=pose(a);m.scale.x=.12;m.scale.y=.015;m.scale.z=.025;m.color.r=1.;m.color.g=.3;m.color.a=1.;markers.append(m)
            self.goal.publish(PoseStamped(header=m.header,pose=pose(T)))
        self.viz.publish(MarkerArray(markers=markers))

    def observe(self, *, survey=False, wait_timeout=10., pair_attempts=1):
        stamp=lambda m:m.header.stamp.sec+m.header.stamp.nanosec*1e-9
        previous=stamp(self.rgb[-1]) if self.rgb else -1
        def paired():
            if self.info is None or not self.rgb or not self.depth or not self.js:
                return None
            now=self.node.get_clock().now().nanoseconds/1e9
            # 先查深度，再从最新关节反馈向前短路查找，避免每次回调遍历千条历史。
            for m in reversed(self.rgb):
                t = stamp(m)
                if t <= previous or not -IMAGE_SYNC['future_tolerance_s'] <= now-t <= IMAGE_SYNC['max_age_s']:
                    continue
                if (any(abs(stamp(d)-t) < IMAGE_SYNC['depth_skew_s'] for d in reversed(self.depth))
                        and any(abs(stamp(j)-t) < IMAGE_SYNC['joint_skew_s'] for j in reversed(self.js))):
                    return m
            return None
        # 渲染可能丢帧，从两个队列寻找完整且新鲜的 RGB-D 对，避免等待已丢失帧。
        for attempt in range(1, pair_attempts + 1):
            try:
                self.until(lambda: paired() is not None, wait_timeout)
                msg = paired()
                break
            except RuntimeError as exc:
                if str(exc) != 'feedback/service timeout' or pair_attempts == 1:
                    raise
                self.event('rgbd_pair_timeout', attempt=attempt, previous_rgb_s=previous,
                           now_s=self.node.get_clock().now().nanoseconds/1e9,
                           rgb_s=[stamp(m) for m in self.rgb],
                           depth_s=[stamp(d) for d in self.depth],
                           joint_s=stamp(self.js[-1]) if self.js else None,
                           camera_info_present=self.info is not None)
                if attempt == pair_attempts:
                    raise RuntimeError('rgbd_pair_timeout') from exc
                if self.rgb:
                    previous = max(previous, stamp(self.rgb[-1]))
        depth=min(self.depth,key=lambda d:abs(stamp(d)-stamp(msg)))
        self.until(lambda:self.tf.can_transform('base_link','camera_color_optical_frame',Time.from_msg(msg.header.stamp)),3)
        Tbc=matrix(self.tf.lookup_transform('base_link','camera_color_optical_frame',Time.from_msg(msg.header.stamp)).transform)
        try:
            self.until(lambda: bool(self.js) and min(abs(stamp(j)-stamp(msg)) for j in self.js) < IMAGE_SYNC['joint_recheck_s'],3)
        except RuntimeError:
            self.event('sync_diagnostic',image_stamp=stamp(msg),joint_stamps=[stamp(j) for j in list(self.js)[::100]],
                       now=self.node.get_clock().now().nanoseconds/1e9)
            raise
        joint=min(self.js,key=lambda j:abs(stamp(j)-stamp(msg)))
        if abs(stamp(joint)-stamp(msg)) > IMAGE_SYNC['joint_recheck_s']: raise RuntimeError('No image-time joint feedback')
        q=np.array([joint.position[joint.name.index(n)] for n in NAMES])
        bgr=self.bridge.imgmsg_to_cv2(msg,'bgr8');raw_bgr=bgr.copy();z=self.bridge.imgmsg_to_cv2(depth,'passthrough').astype(float)
        if depth.encoding=='16UC1': z*=.001
        elif depth.encoding!='32FC1': raise RuntimeError('Unspecified depth units '+depth.encoding)
        K=np.array(self.info.k).reshape(3,3);D=np.array(self.info.d)
        gray=cv2.cvtColor(bgr,cv2.COLOR_BGR2GRAY)
        parameters=cv2.aruco.DetectorParameters_create()
        parameters.cornerRefinementMethod=cv2.aruco.CORNER_REFINE_SUBPIX
        corners,ids,_=cv2.aruco.detectMarkers(gray,cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50),parameters=parameters)
        found={}
        vision_stages={}
        if ids is not None:
            cv2.aruco.drawDetectedMarkers(bgr,corners,ids)
            for c,mid in zip(corners,ids.flatten()):
                c=c.reshape(4,2);mid=int(mid)
                stages = vision_stages[mid] = dict(raw_decoded=True, pnp='solve_failed',
                                                  depth='not_evaluated')
                obj=square_marker_object_points(.05)
                ok,rv,tv=cv2.solvePnP(obj,c.astype(np.float32),K,D)
                if not ok: continue
                projected,_=cv2.projectPoints(obj,rv,tv,K,D)
                reproj=float(np.sqrt(np.mean(np.sum((projected.reshape(4,2)-c)**2,axis=1))))
                stages.update(pnp='reprojection_rejected', reprojection_px=reproj)
                if reproj>1.5: continue
                stages.update(pnp='passed', depth='insufficient_samples')
                center=c.mean(axis=0)
                mask=np.zeros(z.shape,np.uint8);cv2.fillConvexPoly(mask,np.round(c*.65+center*.35).astype(np.int32),1)
                yy,xx=np.where((mask>0)&np.isfinite(z)&(z>.03)&(z<3.))
                if len(xx)<25: continue
                zz=z[yy,xx];med=np.median(zz);keep=np.abs(zz-med)<.025
                xx,yy,zz=xx[keep],yy[keep],zz[keep]
                if len(xx)<25: continue
                pts=np.column_stack(((xx-K[0,2])*zz/K[0,0],(yy-K[1,2])*zz/K[1,1],zz))
                _,_,vt=np.linalg.svd(pts-pts.mean(axis=0),full_matrices=False)
                normal=vt[-1];ray=np.array([(center[0]-K[0,2])/K[0,0],(center[1]-K[1,2])/K[1,1],1.])
                distance=float(normal@pts.mean(axis=0)/(normal@ray));pc=distance*ray
                agreement = max(.08, min(.25, .12*distance)) if survey else .08
                stages.update(depth='pnp_disagreement', agreement_m=agreement,
                              pnp_depth_error_m=float(np.linalg.norm(pc-tv.ravel())))
                if np.linalg.norm(pc-tv.ravel())>agreement: continue
                stages['depth'] = 'passed'
                if normal@(-pc)<0: normal=-normal
                R=cv2.Rodrigues(rv)[0];up=R[:,1]-normal*np.dot(normal,R[:,1]);up/=np.linalg.norm(up)
                R=np.column_stack((np.cross(up,normal),up,normal))
                Tcm=np.eye(4);Tcm[:3,:3]=R;Tcm[:3,3]=pc
                uv_err=float(np.linalg.norm(center-[K[0,2],K[1,2]]))
                obs=dict(id=mid,T=Tbc@Tcm,camera=Tbc,q=q,stamp_s=stamp(msg),uv=center,
                    center_error_px=uv_err,distance_m=float(np.linalg.norm(pc)),depth_m=distance,
                    pnp_position_m=tv.ravel(),depth_position_m=pc,reprojection_px=reproj,
                    plane_rms_m=float(np.sqrt(np.mean(((pts-pts.mean(axis=0))@normal)**2))),
                    pnp_link1_yaw_rad=float(q[0]))
                found[mid]=obs
                cv2.putText(bgr,f'ID{mid} {distance:.3f}m',(int(center[0]),int(center[1])+30),cv2.FONT_HERSHEY_SIMPLEX,.45,(0,0,255),1)
        ann=self.bridge.cv2_to_imgmsg(bgr,'bgr8');ann.header=msg.header;self.annotated.publish(ann)
        return found,dict(rgb=bgr,raw_rgb=raw_bgr,depth=z,K=K,D=D,stamp_s=stamp(msg),
            depth_stamp_s=stamp(depth),joint_stamp_s=stamp(joint),Tbc=Tbc,q=q,
            source_depth_encoding=depth.encoding,vision_stages=vision_stages)

    def joints_goal(self,q):
        return Constraints(joint_constraints=[JointConstraint(joint_name=n,position=float(v),tolerance_above=1e-5,tolerance_below=1e-5,weight=1.) for n,v in zip(NAMES,q)])
    def pose_goal(self,T):
        p=pose(T);pos=PositionConstraint();pos.header.frame_id='base_link';pos.link_name='Link6';pos.weight=1.
        # 规划使用最终容差的一半，为控制跟踪误差留量；最终验收容差保持不变。
        pos.constraint_region.primitives=[SolidPrimitive(type=SolidPrimitive.SPHERE,dimensions=[POS_TOL*.5])]
        cp=Pose();cp.position=p.position;cp.orientation.w=1.;pos.constraint_region.primitive_poses=[cp]
        ori=OrientationConstraint();ori.header.frame_id='base_link';ori.link_name='Link6';ori.weight=1.;ori.orientation=p.orientation
        ori.parameterization=OrientationConstraint.ROTATION_VECTOR
        ori.absolute_x_axis_tolerance=ori.absolute_y_axis_tolerance=ori.absolute_z_axis_tolerance=float(ANG_TOL*.5/np.sqrt(3))
        return Constraints(position_constraints=[pos],orientation_constraints=[ori])
    def plan(self,q,goal,seconds=2.):
        r=GetMotionPlan.Request();m=r.motion_plan_request
        m.group_name='rm_group';m.pipeline_id='ompl';m.planner_id=self.args.planner_id
        m.start_state=robot_state(q);m.goal_constraints=[goal];m.allowed_planning_time=float(seconds)
        m.num_planning_attempts=1;m.max_velocity_scaling_factor=m.max_acceleration_scaling_factor=self.args.speed_percent/100
        tick=time.perf_counter();res=self.call(self.clients['plan'],r,seconds+5).motion_plan_response
        self.stats['planning_ms']+=(time.perf_counter()-tick)*1000;self.stats['planning_calls']+=1
        return res.trajectory if res.error_code.val==1 and res.trajectory.joint_trajectory.points else None
    def ik(self,T,seeds,on_request=None,timeout_s=.03,max_solutions=None,cache=None,
           cache_mode='rounded_success',cache_context=None,existing_solutions=()):
        sols=list(existing_solutions)
        for seed_rank,seed in enumerate(seeds):
            cache_key = None
            if cache is not None:
                target_pose = np.r_[T[:3,3], Rotation.from_matrix(T[:3,:3]).as_quat()]
                if cache_mode == 'exact_success_only':
                    cache_key = (tuple(map(float, target_pose)), tuple(map(float, seed)),
                                 float(timeout_s), cache_context)
                else:
                    cache_key = (tuple(np.round(target_pose[:3],3)),
                                 tuple(np.round(target_pose[3:],3)),
                                 tuple(np.round(seed,4)))
                cached = cache.get(cache_key)
                if cached is not None:
                    q = cached.copy()
                    accepted = (np.allclose(self.fk(q),T,atol=1e-3) and self.valid(q) and
                                not any(np.max(np.abs(q-old))<=.05 for old in sols))
                    reason = 'cache_hit' if accepted else 'cached_solution_rejected'
                    if accepted:
                        sols.append(q)
                    if on_request is not None:
                        on_request(dict(seed_rank=seed_rank,seed=seed,ik_success=accepted,
                            accepted=accepted,reason=reason,duration_ms=0.,solution=q,
                            cache_hit=True))
                    if accepted and max_solutions is not None and len(sols) >= max_solutions:
                        break
                    continue
            r=GetPositionIK.Request();ik=r.ik_request;ik.group_name='rm_group';ik.ik_link_name='Link6'
            ik.pose_stamped=PoseStamped();ik.pose_stamped.header.frame_id='base_link';ik.pose_stamped.pose=pose(T)
            ik.robot_state=robot_state(seed);ik.avoid_collisions=True
            ik.timeout.sec=int(timeout_s);ik.timeout.nanosec=round((timeout_s-int(timeout_s))*1e9)
            tick=time.perf_counter()
            client = self.clients['ik']
            sent = False
            transport_status = 'service_unavailable'
            try:
                if not client.service_is_ready():
                    raise RuntimeError('MoveIt IK service unavailable')
                transport_status = 'client_send_error'
                future = client.call_async(r)
                sent = True
                transport_status = 'client_wait_failed'
                self.until(future.done, 2.)
                transport_status = 'client_response_error'
                res = future.result()
                if res is None:
                    raise RuntimeError('MoveIt IK service returned no response')
            except Exception:
                duration_ms = (time.perf_counter() - tick) * 1000
                if sent:
                    self.stats['ik_calls'] += 1
                    self.stats['ik_ms'] += duration_ms
                if on_request is not None:
                    on_request(dict(seed_rank=seed_rank, seed=seed, sent=sent, transport_status=transport_status,
                        ik_success=False, accepted=False, reason=transport_status, duration_ms=duration_ms,
                        error_code=None, solution=None, cache_hit=False))
                raise
            duration_ms=(time.perf_counter()-tick)*1000
            self.stats['ik_calls']+=1;self.stats['ik_ms']+=duration_ms
            q=None;accepted=False;reason='moveit_ik_failed';pe=None;ae=None
            if res.error_code.val==1:
                js=res.solution.joint_state;q=np.array([js.position[js.name.index(n)] for n in NAMES])
                pe,ae=errors(self.fk(q),T)
                if pe>POS_TOL or ae>ANG_TOL:
                    reason='fk_error'
                elif not self.valid(q):
                    reason='collision_or_state_invalid'
                elif any(np.max(np.abs(q-o))<=.05 for o in sols):
                    reason='duplicate_solution'
                else:
                    sols.append(q);accepted=True;reason='accepted'
                    if cache is not None:
                        cache[cache_key] = q.copy()
            if on_request is not None:
                on_request(dict(seed_rank=seed_rank,seed=seed,ik_success=res.error_code.val==1,
                                accepted=accepted,reason=reason,duration_ms=duration_ms,
                                error_code=int(res.error_code.val),solution=q,cache_hit=False,sent=True,
                                fk_position_error_m=pe,fk_orientation_error_rad=ae))
            if accepted and max_solutions is not None and len(sols) >= max_solutions:
                break
        return sols[len(existing_solutions):]
    def seeds(self,T,current,count=4):
        fallback=[current,np.zeros(6)]
        if not self.mode.startswith('map_'): return fallback
        self.stats['map_requests']+=1
        cache = getattr(self, 'map_seed_cache', None)
        cache_key = (tuple(np.round(np.asarray(T).reshape(-1), 9)), int(count))
        cached = cache.get(cache_key) if cache is not None else None
        if cached is not None:
            picked, map_hit = cached
            picked = [q.copy() for q in picked]
            self.stats['map_seed_cache_hits']+=1
            self.stats['map_hits']+=int(map_hit)
        else:
            tick=time.perf_counter()
            self.stats['map_queries']+=1
            map_hit=bool(self.map.hit(T))
            self.stats['map_hits']+=int(map_hit)
            picked=[]
            for q in self.map.seeds(T,max(16,count*4)):
                pe,ae=errors(self.map.model.fk(q),T)
                if pe<=.10 and ae<=np.deg2rad(45) and all(np.max(np.abs(q-v))>.15 for v in picked): picked.append(q)
                if len(picked)==count: break
            self.stats['map_seeds']+=len(picked)
            self.stats['map_ms']+=(time.perf_counter()-tick)*1000
            if cache is not None:
                cache[cache_key]=(tuple(q.copy() for q in picked), map_hit)
        # 地图空格为未知，始终保留当前姿态和零位初值兜底。
        return [*picked,*fallback]
    def audit(self,qs):
        for a,b in zip(qs[:-1],qs[1:]):
            for f in np.linspace(0,1,max(2,int(np.ceil(np.max(np.abs(b-a))/.04))+1)):
                if not self.valid(a+(b-a)*f): return False
        return True
    def trajectory_q(self,traj):
        jt=traj.joint_trajectory
        return np.array([[p.positions[jt.joint_names.index(n)] for n in NAMES] for p in jt.points])
    def run_trajectory(self,traj):
        tick=time.perf_counter();current=self.q();qs=self.trajectory_q(traj)
        if np.max(np.abs(qs[0]-current))>.015 or not self.audit(np.vstack([current,qs])): raise RuntimeError('planned path audit failed')
        if hasattr(self, 'recovery_deadline'):
            last = traj.joint_trajectory.points[-1].time_from_start
            duration = last.sec + last.nanosec * 1e-9
            if time.monotonic() + duration + 2. > self.recovery_deadline:
                raise RuntimeError('visual_recovery_insufficient_execution_budget')
        h=self.execute.send_goal_async(ExecuteTrajectory.Goal(trajectory=traj))
        try:
            self.until(h.done,5)
        except RuntimeError:
            if hasattr(self, 'recovery_deadline'):
                # 若接收反馈迟到，收到后也取消已发出的恢复动作。
                def cancel_if_accepted(future):
                    goal_handle = future.result()
                    if goal_handle is not None and goal_handle.accepted:
                        goal_handle.cancel_goal_async()
                h.add_done_callback(cancel_if_accepted)
            raise
        handle=h.result()
        if not handle.accepted: raise RuntimeError('execution rejected')
        f=handle.get_result_async();last=traj.joint_trajectory.points[-1].time_from_start
        try: self.until(f.done,last.sec+last.nanosec*1e-9+20)
        except Exception:
            handle.cancel_goal_async();raise
        if f.result().result.error_code.val!=1: raise RuntimeError('execution failed')
        self.arrival(qs[-1]);self.stats['execution_ms']+=(time.perf_counter()-tick)*1000
        self.motion_record('moveit_execute',current,qs[-1],qs,dict(action_error_code=f.result().result.error_code.val,
            duration_s=last.sec+last.nanosec*1e-9))
    def arrival(self,target,timeout=10):
        stable=0;deadline=time.monotonic()+timeout
        deadline=min(deadline, getattr(self, 'recovery_deadline', float('inf')))
        while time.monotonic()<deadline:
            self.spin(.1)
            stable=stable+1 if np.max(np.abs(self.q()-target))<.008 else 0
            if stable>=3: return
        raise RuntimeError('measured arrival failed')
    def run_movej(self,q):
        if not self.audit([self.q(),q]): raise RuntimeError('direct joint interpolation collides; no execution')
        self.movej_ack=None;tick=time.perf_counter();start=self.q()
        self.movej.publish(Movej(joint=list(map(float,q)),speed=100,dof=6,trajectory_connect=0,block=False))
        self.until(lambda:self.movej_ack is not None,5)
        if not self.movej_ack: raise RuntimeError('simulation MoveJ rejected')
        try: self.arrival(q,float(np.max(np.abs(q-start))/np.deg2rad(10)+20))
        except Exception: self.stop.publish(Empty());raise
        self.stats['execution_ms']+=(time.perf_counter()-tick)*1000
        self.motion_record('simulation_movej',start,q,[start,q],dict(acceptance=True,speed_percent=100,
            path_scope='sampled straight joint interpolation; not a hardware controller timing model'))
    def motion_record(self,transport,start,goal,path,extra):
        self.motion_seq+=1;directory=self.out/'motions';directory.mkdir(exist_ok=True)
        data=dict(mode=self.mode,transport=transport,start_q=start,goal_q=goal,
            sampled_q=path,actual_q=self.q(),wall_time_s=time.time(),**extra)
        (directory/f'{self.motion_seq:04d}.json').write_text(json.dumps(data,default=plain,indent=2)+'\n')
    def transit(self,q):
        if np.max(np.abs(self.q()-q))<.005: return
        tr=self.plan(self.q(),self.joints_goal(q),5.)
        if tr is None: raise RuntimeError('transit planning unsolved')
        self.run_trajectory(tr)

    def choose(self,obs):
        current=self.q();Tlc=matrix(self.tf.lookup_transform('Link6','camera_color_optical_frame',Time()).transform)
        begin=time.monotonic();last_tier=None;viable=[];count_at_start=self.stats['candidate_count']
        for tier in candidate_tiers(obs['T'][:3,3],obs['camera'][:3,3],obs['T'][:3,:3],preferred=self.args.distance):
            viable=[]
            for c in tier:
                if time.monotonic()-begin>self.args.budget or self.stats['candidate_count']-count_at_start>=self.args.max_candidates:
                    if viable: break
                    self.event('search_budget_exhausted',obs['id'],last_tier=last_tier)
                    return None
                last_tier={k:v for k,v in c.items() if k!='camera'}
                self.stats['candidate_count']+=1;target=c['camera']@np.linalg.inv(Tlc)
                if self.model.exclusion(target):
                    self.stats['analytic_exclusions']+=1
                    continue
                if self.mode=='moveit_direct':
                    tr=self.plan(current,self.pose_goal(target),min(.25,max(.05,self.args.budget-(time.monotonic()-begin))))
                    solutions=[] if tr is None else [self.trajectory_q(tr)[-1]]
                else:
                    tr=None;solutions=self.ik(target,self.seeds(target,current))
                for q in solutions:
                    pe,ae=errors(self.fk(q),target)
                    margin=float(symmetric_limit_margin_array(q,LIMITS))
                    dq=float(np.max(np.abs(q-current)))
                    if pe>POS_TOL or ae>ANG_TOL or margin<.02 or dq>3.: continue
                    if self.mode=='map_moveit': tr=self.plan(current,self.joints_goal(q),.25)
                    if self.mode in ('moveit_direct','map_moveit'):
                        if tr is None or not self.audit(np.vstack([current,self.trajectory_q(tr)])): continue
                    elif not self.audit([current,q]): continue
                    viable.append(( (abs(c['roll_deg']),-margin,dq),dict(candidate=c,q=q,target=target,trajectory=tr,
                        margin=margin,dq=dq,position_error_m=pe,angle_error_rad=ae)))
            if viable:
                chosen=min(viable,key=lambda v:v[0])[1]
                self.event('candidate_ready',obs['id'],camera=chosen['candidate']['camera'],
                    tier={k:v for k,v in chosen['candidate'].items() if k!='camera'},
                    q=chosen['q'],candidate_count=self.stats['candidate_count'])
                return chosen
        self.event('search_space_exhausted_unknown',obs['id'])
        return None

    def save_frame(self,path,frame,obs=None):
        depth = frame['depth']
        # 32FC1 原始像素已是 float32。仅存盘恢复原精度，在线仍使用 float64 运算。
        if frame.get('source_depth_encoding') == '32FC1':
            depth = depth.astype(np.float32, copy=False)
        artifacts=save_capture_images(path.parent,path.name,frame['raw_rgb'],depth,
            '32FC1',self.info.k,self.info.d)
        d={k:v for k,v in frame.items() if k not in ('rgb','raw_rgb','depth')}
        d['image_shape'] = list(depth.shape)
        if obs:d['observation']=obs
        d.update(artifacts)
        path.with_suffix('.json').write_text(json.dumps(d,default=plain,indent=2)+'\n')

    def run(self):
        self.mode='setup';self.event('home_start');self.transit(self.home)
        found,frame=self.observe();self.save_frame(self.out/'home_start',frame)
        # 从图像动态识别 ID，不输入固定目标列表或位置。
        for degrees in (0.,-20.,-10.,10.,20.,0.):
            self.event('scan',offset_deg=degrees)
            q=self.home.copy();q[0]+=np.deg2rad(degrees);self.transit(q);self.spin(.4)
            found,frame=self.observe()
            for mid,o in found.items():
                if mid not in self.known or o['center_error_px']<self.known[mid]['center_error_px']: self.known[mid]=o
            self.save_frame(self.out/f'scan_{degrees:+.0f}',frame)
        self.transit(self.home)
        if not self.known: raise RuntimeError('No RGB-D marker detections; nothing to inspect')
        self.event('scan_complete',ids=sorted(self.known))
        (self.out/'observed_targets.json').write_text(json.dumps(self.known,default=plain,indent=2)+'\n')
        # 各模式共用本轮视觉发现的目标；执行时重新观测，不使用场景真值。
        for mode in self.args.modes:
            self.mode=mode;self.progress={};folder=self.out/mode;folder.mkdir()
            for index,mid in enumerate(sorted(self.known)):
                self.reset_stats();start=time.perf_counter();self.event('target_selected',mid,index=index+1,total=len(self.known))
                row=dict(mode=mode,id=mid,selected=False,executed=False,capture_saved=False,reason='unresolved')
                try:
                    self.transit(self.home);self.transit(self.known[mid]['q']);self.spin(.3)
                    obs,frame=self.observe()
                    if mid not in obs: raise RuntimeError('target_not_visible_at_scan_posture')
                    (folder/f'id{mid}_input.json').write_text(json.dumps(obs[mid],default=plain,indent=2)+'\n')
                    row['transit_ms']=(time.perf_counter()-start)*1000
                    search_start=time.perf_counter()
                    pick=self.choose(obs[mid])
                    row['initial_search_ms']=(time.perf_counter()-search_start)*1000
                    if pick is None: raise RuntimeError('unknown_no_candidate_within_budget')
                    row['selected']=True
                    c=pick['candidate'];row.update({k:v for k,v in c.items() if k!='camera'})
                    row['joint_delta_rad']=pick['dq']
                    (folder/f'id{mid}_candidate.json').write_text(json.dumps({k:v for k,v in pick.items() if k!='trajectory'},default=plain,indent=2)+'\n')
                    self.event('executing',mid,camera=c['camera'])
                    if mode in ('moveit_direct','map_moveit'): self.run_trajectory(pick['trajectory'])
                    else: self.run_movej(pick['q'])
                    pe,ae=errors(self.fk(self.q()),pick['target']);row.update(actual_position_error_m=pe,actual_angle_error_rad=ae)
                    row['executed']=True;self.event('arrived',mid)
                    # 关节到位由执行接口确认；记录位姿残差并采集，不以照片质量中止流程。
                    self.spin(.3);observed,frame=self.observe();o=observed.get(mid)
                    self.save_frame(folder/f'id{mid}_photo',frame,o)
                    row['capture_saved']=True
                    row['reason']='capture_saved'
                    self.event('photo_saved',mid,path=str(folder/f'id{mid}_photo_rgb.png'))
                except Exception as exc:
                    row['reason']=str(exc);self.event('target_failed',mid,reason=str(exc))
                self.transit(self.home)
                row.update(self.stats);row['total_ms']=(time.perf_counter()-start)*1000
                self.rows.append(row);self.save()
            self.event('home_return');self.transit(self.home)
            observed,frame=self.observe();self.save_frame(folder/'home_return',frame)
        self.event('complete',captures=sum(r.get('capture_saved',False) for r in self.rows),trials=len(self.rows))

    def save(self):
        fields=list(dict.fromkeys(k for r in self.rows for k in r))
        with (self.out/'comparison.csv').open('w') as f:
            w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(self.rows)
        summary={}
        for mode in self.args.modes:
            rows=[r for r in self.rows if r['mode']==mode]
            if rows:
                summary[mode]=dict(targets=len(rows),selected=sum(r['selected'] for r in rows),
                    executed=sum(r['executed'] for r in rows),photos=sum(r.get('capture_saved',False) for r in rows),
                    p50_total_ms=float(np.percentile([r['total_ms'] for r in rows],50)),
                    p95_total_ms=float(np.percentile([r['total_ms'] for r in rows],95)))
        (self.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--map-data',type=Path,default=ROOT/'data/reachability/rm65-controller-d455-f120-20261115')
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--modes',choices=MODES,nargs='+',default=list(MODES))
    p.add_argument('--distance',type=float,default=.55)
    p.add_argument('--budget',type=float,default=45.,help='candidate search seconds per target/refinement')
    p.add_argument('--max-candidates',type=int,default=1500)
    p.add_argument('--planner-id',default=json.loads((ROOT/'config/planning/inspection_planning.json').read_text())['planner_id'] if (ROOT/'config/planning/inspection_planning.json').exists() else 'RRTConnectkConfigDefault')
    p.add_argument('--speed-percent',type=int,default=15)
    add_depth_recording_argument(p)
    args=p.parse_args()
    if not .4<=args.distance<=.7 or args.budget<=0 or args.max_candidates<1: p.error('invalid search parameters')
    rclpy.init();app=None
    try:
        app=Inspection(args);app.run()
        successful = bool(app.rows) and all(r.get('capture_saved',False) for r in app.rows)
        finish_depth_recording(app.out, args.depth_recording, successful)
        if not successful:
            raise SystemExit(2)
    finally:
        if app: app.node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__': main()
