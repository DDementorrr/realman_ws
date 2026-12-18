#!/usr/bin/env python3
"""离线回归：作业只到位采集，运动故障与采集故障分别处理，预览可选。"""
import json
import io
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import numpy as np
import cv2
import rclpy
from sensor_msgs.msg import Image, CameraInfo, JointState
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
from moveit_msgs.msg import RobotTrajectory
from inspection_pkg.hardware_auto_inspection_v2 import HardwareAutoInspectionV2, ExecutionCancelled
from inspection_pkg.site_inspection_walkthrough import Walkthrough
from inspection_pkg.inspection_safety import NAMES
from inspection_core.kinematic_bounds import ReachBounds
from inspection_pkg.capture_artifacts import depth_color

ROOT=Path(__file__).resolve().parents[1]
class FlowTests(unittest.TestCase):
    def app(self):
        a=HardwareAutoInspectionV2.__new__(HardwareAutoInspectionV2)
        a.model_xml='<robot name="offline"/>';a.scene_hash='scene';a.route=[];a.previews=[];a.target_results=[]
        a.home=np.zeros(6);a.args=SimpleNamespace(targets=[0,2]);a.calls=[]
        a.execution_authorized=False;a.home_return_attempted=False;a.home_return_status='not_attempted'
        a.last_view_candidate=None
        a.q=lambda:np.zeros(6);a.spin=lambda seconds:None;a.scene_signature=lambda:'scene'
        a.publish_markers=lambda *args:None;a.event=lambda name,**kw:a.calls.append((name,kw))
        a.preview_pub=SimpleNamespace(publish=lambda msg:None)
        a.approve=lambda **kw:a.calls.append(('approve',{}));a.save_progress=lambda:None
        a.validate_candidate_pose=lambda r:None
        def plan(start,goal,label,path_constraint=None):
            a.calls.append(('plan',dict(label=label)))
            a.route.append(dict(label=label,goal_rad=goal.tolist(),path_rad=[start.tolist(),goal.tolist()]))
            a.previews.append(RobotTrajectory())
        a.plan=plan
        def mock_move(q):
            a.calls.append(('move',dict(q=q.tolist())))
            a.q = lambda: q.copy()
        a.move=mock_move
        return a

    def test_typo_retries_until_explicit_approval(self):
        a=self.app()
        with patch('sys.stdin',io.StringIO('EXCUTE\nexecute\n')), \
             patch('select.select',return_value=([True],[],[])), \
             patch('rclpy.ok',return_value=True), patch('sys.stdout',io.StringIO()):
            a.wait_for_approval()
        self.assertFalse(a.execution_authorized)
        self.assertEqual(a.calls,[])

    def test_cancel_and_eof_do_not_authorize(self):
        for text in ('q\n',''):
            a=self.app()
            with patch('sys.stdin',io.StringIO(text)), \
                 patch('select.select',return_value=([True],[],[])), \
                 patch('rclpy.ok',return_value=True), patch('sys.stdout',io.StringIO()):
                with self.assertRaises(ExecutionCancelled): a.wait_for_approval()
            self.assertFalse(a.execution_authorized)

    def test_no_home_recovery_before_authorization(self):
        a=self.app()
        self.assertFalse(a.return_home_after_error('preflight or input failure'))
        self.assertFalse(a.home_return_attempted)
        self.assertEqual(a.calls,[])

    def test_authorized_error_still_returns_home(self):
        a=self.app();a.execution_authorized=True;a.in_flight=False;a.command=object()
        a.q=lambda: np.ones(6)*.1
        def arrive(q):
            a.calls.append(('move',dict(q=q.tolist())))
            a.q=lambda: q.copy()
        a.move=arrive
        self.assertTrue(a.return_home_after_error('motion flow error'))
        self.assertTrue(a.home_return_attempted)
        self.assertEqual(a.home_return_status,'succeeded')
        self.assertEqual([x[0] for x in a.calls],['home_return_started','plan','move','home_return_succeeded'])

    def test_photo_exception_is_recorded_and_next_target_runs(self):
        a=self.app()
        with tempfile.TemporaryDirectory() as td:
            a.output=Path(td)
            def select(mid):
                candidate={'id':mid,'joints':[.1]*6,'marker':[0.,0.,0.],
                    'normal_base':[0.,1.,0.],'D':.4,'target_Link6_matrix':np.eye(4).tolist()}
                (a.output/f'plan_best_pose_id_{mid}.json').write_text(json.dumps({'candidate':candidate}))
            a.plan_marker_view=select
            a.capture=lambda *args,**kw:(_ for _ in ()).throw(RuntimeError('camera unavailable'))
            a.run_automatic()
        self.assertEqual([r['label'] for r in a.target_results],['id_0','home_after_id_0','id_2','home_after_id_2'])
        self.assertEqual([x[1]['label'] for x in a.calls if x[0]=='plan'],['id_0','home_after_id_0','id_2','home_after_id_2'])
        # 正式流程逐段规划后运动，不额外预规划整条路线。
        order=[x[0] for x in a.calls if x[0] in ('plan','move')]
        self.assertEqual(order,['plan','move']*4)

    def test_motion_error_is_not_downgraded_to_photo_warning(self):
        a=self.app();a.plan(np.zeros(6),np.ones(6)*.1,'id_0')
        a.move=lambda q:(_ for _ in ()).throw(RuntimeError('driver rejected'))
        with self.assertRaisesRegex(RuntimeError,'driver rejected'):a.execute_item(a.route[0],0)
        self.assertEqual(a.target_results,[])

    def test_capture_records_without_photo_quality_decision(self):
        with tempfile.TemporaryDirectory() as td:
            bridge=CvBridge();im=bridge.cv2_to_imgmsg(np.zeros((10,10,3),np.uint8),'bgr8')
            im.header.stamp.sec=1;im.header.frame_id='camera_color_optical_frame'
            dep=bridge.cv2_to_imgmsg(np.ones((10,10),np.uint16)*900,'16UC1');dep.header=im.header
            tf=TransformStamped();tf.transform.rotation.w=1.
            js=JointState(name=NAMES,position=[0.]*6);js.header=im.header
            a=Walkthrough.__new__(Walkthrough);a.output=Path(td);a.bridge=bridge;a.joints=[js]
            a.depth_history=[dep];a.annotated_history=[];a.spin=lambda seconds:None
            a.latest_info=CameraInfo(k=[1.,0.,5.,0.,1.,5.,0.,0.,1.]);a.cfg={}
            a.node=SimpleNamespace(get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:im.header.stamp)))
            a.tf=SimpleNamespace(can_transform=lambda *args:True,lookup_transform=lambda *args:tf)
            a.wait_for_capture_inputs=lambda *args:im
            a.observation_history=[dict(id=0,stamp_s=1.,observation_pass=False,xyz_m=[.2,0.,.9])]
            result=a.capture('id_0',0,require_marker=False,quality_warnings=True,view_tier={'D':.3,'aim_dev_deg':0.})
            self.assertEqual(result['quality_evaluation'],'not_performed')
            self.assertNotIn('capture_quality',result)
            self.assertEqual(result['aruco_detections'],[])
            self.assertTrue((a.output/'001_id_0_rgb.png').exists())
            self.assertTrue((a.output/'001_id_0_depth.png').exists())
            self.assertTrue((a.output/'001_id_0_aruco.png').exists())
            np.testing.assert_array_equal(np.load(a.output/result['files']['depth_raw']),np.full((10,10),900,np.uint16))
            display=cv2.imread(str(a.output/result['files']['depth']))
            self.assertEqual(display.shape,(10,10,3))
            self.assertFalse(np.all(display[:,:,0]==display[:,:,1]))

    def test_depth_units_invalid_values_and_fixed_display_range(self):
        # 毫米与米输入映射一致，无效深度黑色；固定范围之外饱和显示。
        millimeters=np.array([[0,250,900,3000,4000,65535]],np.uint16)
        meters=np.array([[np.nan,.25,.9,3.,4.,np.inf]],np.float32)
        np.testing.assert_array_equal(depth_color(millimeters,'16UC1'),depth_color(meters,'32FC1'))
        display=depth_color(meters,'32FC1')
        self.assertTrue((display[0,0]==0).all())
        np.testing.assert_array_equal(display[0,3],display[0,4])

    def test_reach_bound_does_not_exclude_independent_fk_samples(self):
        import sys
        sys.path.insert(0,str(ROOT/'tools'))
        from commissioning_arm_feedback import fk
        import xacro
        from ament_index_python.packages import get_package_share_directory
        model = Path(get_package_share_directory('rm_description'))/'urdf/rm65b_ctag2f120.urdf.xacro'
        xml = xacro.process_file(str(model), mappings={'wrist_camera':'true'}).toxml()
        bounds=ReachBounds(xml);rng=np.random.default_rng(113)
        with tempfile.TemporaryDirectory() as directory:
            urdf = Path(directory)/'robot.urdf'
            urdf.write_text(xml)
            for q in rng.uniform(-2,2,(250,6)):
                self.assertFalse(bounds.excluded(fk(urdf,q)))
        impossible=np.eye(4);impossible[:3,3]=[2.,2.,2.]
        self.assertTrue(bounds.excluded(impossible))
if __name__=='__main__':unittest.main()
