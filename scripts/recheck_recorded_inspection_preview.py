#!/usr/bin/env python3
"""Read-only revalidation of this commissioning session's recorded candidates.
Never executes or refreshes target detections; real execution always replans
from live images in run_hardware_inspection_v2.sh --execute.
"""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
import rclpy
from inspection_pkg.hardware_auto_inspection_v2 import HardwareAutoInspectionV2

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('recorded',type=Path);p.add_argument('output',type=Path);args=p.parse_args()
doc=json.loads((args.recorded/'route_progress.json').read_text())
route=doc['route'];ids=[x['target_id'] for x in route if 'target_id' in x]
if not ids or len(route)!=len(ids)+1 or route[-1]['label']!='home_return':
    raise SystemExit('Recorded route is incomplete; cannot publish a complete preview')
args.output.mkdir(parents=True,exist_ok=False)
rclpy.init(args=[])
app=HardwareAutoInspectionV2(SimpleNamespace(output=args.output,targets=ids,speed_percent=5,arm_ip='192.168.124.18'))
try:
    app.preflight()
    if app.model_xml!=(args.recorded/'robot.urdf').read_text() or app.semantic!=(args.recorded/'robot.srdf').read_text():
        raise RuntimeError('Recorded/live model mismatch')
    if np.max(abs(app.home-np.array(doc['home_rad'])))>np.deg2rad(.2):raise RuntimeError('Home changed')
    app.preview_provenance='recorded_live_visual_candidates_replanned_readonly'
    q=app.home.copy()
    for old in route:
        if 'candidate' in old:app.validate_candidate_pose(old['candidate'])
        q=app.plan(q,np.array(old['goal_rad']),old['label'])
        for key in ('candidate','target_id'):
            if key in old:app.route[-1][key]=old[key]
        app.save_progress()
    app.publish_markers();app.finalize_preview();app.spin(2)
    (args.output/'summary.json').write_text(json.dumps(dict(status='preview_only',motion_commands_sent=0,
        recorded_source=str(args.recorded),scope='recorded targets revalidated; not a new live target selection'),indent=2))
finally:
    app.events.close();app.node.destroy_node()
    if rclpy.ok():rclpy.shutdown()
