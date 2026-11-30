#!/usr/bin/env python3
"""Read-only guard for reusing a previously running robot_state_publisher."""
import json
import sys
import time
import xml.etree.ElementTree as ET
import rclpy
from rclpy.qos import QoSProfile,DurabilityPolicy
from std_msgs.msg import String

rclpy.init();n=rclpy.create_node('joint_demo_description_check');seen=[]
sub=n.create_subscription(String,'/robot_description',lambda m:seen.append(m.data),
    QoSProfile(depth=10,durability=DurabilityPolicy.TRANSIENT_LOCAL))
start=time.monotonic()
while time.monotonic()-start<10 and not seen:rclpy.spin_once(n,timeout_sec=.1)
expected=json.load(open(sys.argv[1]))['controller_dh']['d'][5]
try:
    if not seen:raise RuntimeError('no robot_description received')
    for text in seen:
        origin=ET.fromstring(text).find("joint[@name='joint6']/origin")
        xyz=[float(x)for x in origin.get('xyz').split()]
        if abs(xyz[1]+expected)>1e-6:raise RuntimeError('existing RSP d6 differs: stop old display/RSP before launching demo view')
    print('Existing robot description d6 matches controller.')
finally:n.destroy_node();rclpy.shutdown()
