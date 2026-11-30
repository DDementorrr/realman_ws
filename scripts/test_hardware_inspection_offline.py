#!/usr/bin/env python3
"""Core ROS/MoveIt integration check in domain 87, without any hardware node.
Start the planning-only stack specified in the repair guide first.
"""
import argparse
import json
import os
from pathlib import Path
from types import SimpleNamespace
import time
import xml.etree.ElementTree as ET
import numpy as np
import rclpy
from rclpy.parameter import Parameter
from inspection_pkg.hardware_auto_inspection_v2 import HardwareAutoInspectionV2, planning_defaults
from inspection_pkg.inspection_safety import NAMES
from inspection_pkg.align_node import AlignNode

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('--output',type=Path,required=True);p.add_argument('--candidates',type=Path);args=p.parse_args()
if os.environ.get('ROS_DOMAIN_ID')!='87': raise SystemExit('offline test requires domain 87')
args.output.mkdir(parents=True,exist_ok=False)
rclpy.init(args=[])
defaults = planning_defaults()
app = HardwareAutoInspectionV2(SimpleNamespace(
    output=args.output, speed_percent=5, planner_id=defaults['planner_id'],
    planning_time=defaults.get('planning_time_s', 2.),
))
report={'scope':'offline real MoveIt services, no driver or motion publishers'}
try:
    app.spin(1)
    if {'rm_driver','rm_control'} & set(app.node.get_node_names()): raise RuntimeError('Hardware node in test domain')
    values=app.param(['robot_description','robot_description_semantic'])
    app.model_xml=values[0].string_value;app.semantic=values[1].string_value
    xml=ET.fromstring(app.model_xml)
    assert xml.find("link[@name='camera_link']/collision") is not None
    assert all(j.get('type')=='fixed' for j in xml.findall('joint') if j.find('child').get('link').startswith('ctag2f120_'))
    app.lower=[];app.upper=[]
    for name in NAMES:
        lim=xml.find(f"joint[@name='{name}']/limit")
        app.lower.append(float(lim.get('lower')));app.upper.append(float(lim.get('upper')))
    home=np.deg2rad([88.895,-94.393,73.740,.292,110.378,.006])
    try:
        n=app.check_path([home]);report['recorded_home_margin_check']={'passed':True,'checks':n}
    except RuntimeError as e: report['recorded_home_margin_check']={'passed':False,'reason':str(e)}
    # Find a robust state only to exercise planning APIs if recorded home fails.
    rng=np.random.default_rng(1311);good=None
    for i,q in enumerate([home]+[rng.uniform(np.array(app.lower)+.2,np.array(app.upper)-.2) for _ in range(40)]):
        try: app.check_path([q]);good=q;break
        except RuntimeError: continue
    if good is None: raise RuntimeError('No probe-valid state in bounded test; inspect geometry')
    app.home=good
    t=time.monotonic();q2=good.copy();q2[0]-=np.deg2rad(1.)
    app.plan(good,q2,'offline_one_degree_plan');report['moveit_path']={'passed':True,'seconds':time.monotonic()-t,
        'route':app.route,'start_rad':good.tolist(),'used_recorded_home':bool(np.allclose(good,home))}
    if args.candidates:
        q=home.copy();st=time.monotonic()
        for mid in (0,2,8,15):
            rec=json.loads((args.candidates/f'plan_{mid}.json').read_text())
            if not rec.get('ok'):raise RuntimeError(f'ID{mid} not solved')
            app.validate_candidate_pose(rec)
            goal=np.array(rec['joints']);app.plan(q,goal,f'id_{mid}');q=goal
        app.plan(q,home,'home_return')
        report['four_target_plan']={'seconds':time.monotonic()-st,'route':app.route[1:],
            'movej_commands':sum(len(r['path_rad'])-1 for r in app.route[1:])}
    one=app.scene_signature();app.spin(.2);two=app.scene_signature()
    assert one==two,'scene hash unstable'
    report['scene_signature_stable']=True
    align=AlignNode()
    try:
        # This is the exact dynamic-parameter bug: internal members must change,
        # not merely the parameter server value.
        results=align.set_parameters([Parameter('plan_execute',value=False),Parameter('target_type',value='aruco'),
                                     Parameter('aruco_id',value=15),Parameter('plan_report_dir',value=str(args.output))])
        assert all(r.successful for r in results)
        assert not align.plan_execute and align.target_type=='aruco' and align.aruco[1]==15
        assert align.plan_report_dir==str(args.output)
        report['align_runtime_parameters']=True
    finally: align.destroy_node()
    assert app.command is None and app.stop is None
    report['no_motion_publishers_created']=True
    report['status']='passed'
finally:
    (args.output/'summary.json').write_text(json.dumps(report,ensure_ascii=False,indent=2))
    app.events.close();app.node.destroy_node();rclpy.shutdown()
print(json.dumps({k:v for k,v in report.items() if k!='moveit_path'},ensure_ascii=False,indent=2))
