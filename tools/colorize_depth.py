#!/usr/bin/env python3
"""Publish RViz-friendly pseudo-color for 16UC1 millimetre depth images."""
import argparse
import json
import rclpy
from cv_bridge import CvBridge
import cv2
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--input',default='/camera/aligned_depth_to_color/image_raw')
    p.add_argument('--output',default='/camera/aligned_depth_to_color/image_colorized')
    p.add_argument('--min-m',type=float,default=0.25)
    p.add_argument('--max-m',type=float,default=3.0)
    p.add_argument('--colormap',choices=['turbo','jet','viridis'],default='turbo')
    p.add_argument('--node-name',default='depth_colorizer')
    a=p.parse_args()
    if not 0<=a.min_m<a.max_m: p.error('expected 0 <= min < max')
    rclpy.init();n=rclpy.create_node(a.node_name);bridge=CvBridge()
    pub=n.create_publisher(Image,a.output,2);stat=n.create_publisher(String,a.output+'/stats',2)
    maps={'turbo':cv2.COLORMAP_TURBO,'jet':cv2.COLORMAP_JET,'viridis':cv2.COLORMAP_VIRIDIS}
    def cb(msg):
        if msg.encoding!='16UC1':
            n.get_logger().error(f'expected 16UC1, got {msg.encoding}');return
        mm=bridge.imgmsg_to_cv2(msg,'passthrough')
        valid=(mm>0)&(mm<65535)
        lo,hi=int(a.min_m*1000),int(a.max_m*1000)
        # Fixed metric range prevents frame-to-frame brightness pumping.
        scaled=np.clip((mm.astype(np.float32)-lo)*255/(hi-lo),0,255).astype(np.uint8)
        color=cv2.applyColorMap(scaled,maps[a.colormap]);color[~valid]=0
        out=bridge.cv2_to_imgmsg(color,'bgr8');out.header=msg.header;pub.publish(out)
        valid_mm=mm[valid]
        info=dict(frame_id=msg.header.frame_id,stamp_sec=msg.header.stamp.sec,
            stamp_nanosec=msg.header.stamp.nanosec,source_encoding=msg.encoding,
            unit='mm',valid_fraction=float(valid.mean()),display_min_mm=lo,
            display_max_mm=hi,valid_p10_p50_p90_mm=np.percentile(valid_mm,[10,50,90]).tolist() if valid_mm.size else [])
        stat.publish(String(data=json.dumps(info)))
    sub=n.create_subscription(Image,a.input,cb,qos_profile_sensor_data)
    n.get_logger().info(f'{a.input} -> {a.output}, fixed range {a.min_m:.2f}..{a.max_m:.2f}m, {a.colormap}')
    try:rclpy.spin(n)
    except KeyboardInterrupt:pass
    n.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
