#!/usr/bin/env python3
"""Replay a saved route in RViz. Never publishes any motion command."""
import argparse
import hashlib
import json
from pathlib import Path
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy
from rcl_interfaces.srv import GetParameters
from moveit_msgs.msg import DisplayTrajectory
from visualization_msgs.msg import MarkerArray
from rosidl_runtime_py.set_message import set_message_fields

p=argparse.ArgumentParser(description=__doc__)
p.add_argument('preview',type=Path);p.add_argument('--seconds',type=float,default=60);a=p.parse_args()
d=json.loads(a.preview.read_text())
if d.get('status')!='preview_ready':raise SystemExit('Only complete previews can be replayed')
rclpy.init();n=rclpy.create_node('saved_inspection_preview')
try:
    cli=n.create_client(GetParameters,'/move_group/get_parameters')
    if not cli.wait_for_service(timeout_sec=5):raise RuntimeError('Start the hardware planning stack first')
    fut=cli.call_async(GetParameters.Request(names=['robot_description','robot_description_semantic']))
    rclpy.spin_until_future_complete(n,fut,timeout_sec=5)
    if not fut.done():raise RuntimeError('Model query timeout')
    sig=hashlib.sha256(json.dumps([x.string_value for x in fut.result().values],sort_keys=True).encode()).hexdigest()
    if sig!=d['model_sha256']:raise RuntimeError('Saved preview belongs to another model; regenerate it')
    msg=DisplayTrajectory();set_message_fields(msg,d['display_trajectory'])
    markers=MarkerArray();set_message_fields(markers,json.loads((a.preview.parent/'preview_markers.json').read_text()))
    qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub=n.create_publisher(DisplayTrajectory,'/display_planned_path',qos)
    mpub=n.create_publisher(MarkerArray,'/inspection/task/markers',qos)
    deadline=time.monotonic()+a.seconds;last=0
    while rclpy.ok() and time.monotonic()<deadline:
        if time.monotonic()-last>5:
            pub.publish(msg);mpub.publish(markers);last=time.monotonic()
        rclpy.spin_once(n,timeout_sec=.1)
finally:
    n.destroy_node()
    if rclpy.ok():rclpy.shutdown()
