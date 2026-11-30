#!/usr/bin/env python3
"""Bounded ROS image-chain measurement. Does not start devices or robot nodes."""
import argparse
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import Image, CameraInfo
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=25)
    parser.add_argument('--expected-fps', type=float, default=15)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('camera_stream_verification')
    bridge = CvBridge()
    observations, latest, infos, transforms, subscriptions = {}, {}, {}, {}, []
    topics = {
        'color': '/camera/color/image_raw',
        'depth': '/camera/depth/image_rect_raw',
        'aligned_depth': '/camera/aligned_depth_to_color/image_raw',
    }

    def image_callback(key, msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        age = (node.get_clock().now().nanoseconds * 1e-9) - stamp
        observations.setdefault(key, []).append((time.monotonic(), stamp, age))
        latest[key] = msg

    def info_callback(key, msg):
        infos[key] = dict(width=msg.width, height=msg.height, frame=msg.header.frame_id,
                          k=list(msg.k), d=list(msg.d), distortion_model=msg.distortion_model)

    def tf_callback(msg):
        for t in msg.transforms:
            transforms[t.child_frame_id] = dict(parent=t.header.frame_id,
                translation=[t.transform.translation.x, t.transform.translation.y, t.transform.translation.z],
                rotation_xyzw=[t.transform.rotation.x, t.transform.rotation.y,
                               t.transform.rotation.z, t.transform.rotation.w])

    for key, topic in topics.items():
        subscriptions.append(node.create_subscription(Image, topic,
            lambda m, k=key: image_callback(k, m), qos_profile_sensor_data))
        info_topic = topic.rsplit('/', 1)[0] + '/camera_info'
        subscriptions.append(node.create_subscription(CameraInfo, info_topic,
            lambda m, k=key: info_callback(k, m), qos_profile_sensor_data))
    subscriptions.append(node.create_subscription(TFMessage, '/tf_static', tf_callback,
        QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL)))
    start = time.monotonic()
    while rclpy.ok() and time.monotonic() - start < args.seconds:
        rclpy.spin_once(node, timeout_sec=0.1)

    summary = dict(duration_s=time.monotonic()-start, topics=topics,
                   streams={}, camera_info=infos, static_transforms=transforms)
    for key, topic in topics.items():
        rows = observations.get(key, [])
        if not rows:
            summary['streams'][key] = dict(count=0)
            continue
        msg = latest[key]
        array = bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        stamps = np.array([r[1] for r in rows])
        intervals = np.diff(stamps)
        result = dict(count=len(rows), width=msg.width, height=msg.height,
            encoding=msg.encoding, frame=msg.header.frame_id,
            full_window_fps=len(rows)/summary['duration_s'],
            silence_at_end_s=time.monotonic()-rows[-1][0],
            distinct_stamp_count=len(set(stamps.tolist())),
            receive_fps=(len(rows)-1)/(rows[-1][0]-rows[0][0]) if len(rows)>1 else 0,
            nonincreasing_stamps=int(np.sum(intervals<=0)),
            stamp_gap_p95_ms=float(np.percentile(intervals,95)*1000) if intervals.size else None,
            receive_age_p50_ms=float(np.median([r[2] for r in rows])*1000),
            receive_age_p95_ms=float(np.percentile([r[2] for r in rows],95)*1000),
            last_stamp=float(stamps[-1]))
        if key == 'color':
            cv2.imwrite(str(args.output/'color.png'), bridge.imgmsg_to_cv2(msg, 'bgr8'))
        else:
            np.save(args.output/(key+'.npy'), array)
            valid = array > 0
            result['nonzero_fraction_last_frame'] = float(np.mean(valid))
            if msg.encoding == '16UC1':
                result['depth_unit'] = 'millimetres (ROS 16UC1 depth)'
                result['uint16_max_fraction_last_frame'] = float(np.mean(array == 65535))
                result['fraction_between_0_and_65535'] = float(np.mean((array > 0) & (array < 65535)))
                result['valid_depth_p10_p50_p90_mm'] = np.percentile(array[valid], [10,50,90]).tolist() if valid.any() else []
            display = cv2.applyColorMap(cv2.convertScaleAbs(array, alpha=255/3000), cv2.COLORMAP_TURBO)
            display[~valid] = 0
            cv2.imwrite(str(args.output/(key+'.png')), display)
        summary['streams'][key] = result
    streams = summary['streams']
    summary['all_three_streams_received'] = all(s.get('count',0)>1 for s in streams.values())
    summary['aligned_size_matches_color'] = bool(latest.get('aligned_depth') and latest.get('color') and
        (latest['color'].width,latest['color'].height) == (latest['aligned_depth'].width,latest['aligned_depth'].height))
    summary['expected_fps'] = args.expected_fps
    summary['continuity_pass'] = all(
        s.get('full_window_fps',0) >= 0.8*args.expected_fps and
        s.get('silence_at_end_s',float('inf')) < 1 and
        s.get('nonincreasing_stamps',1) == 0 for s in streams.values())
    summary['stream_chain_pass'] = (summary['all_three_streams_received'] and
        summary['aligned_size_matches_color'] and summary['continuity_pass'])
    (args.output/'stream_summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps(summary, indent=2))
    node.destroy_node()
    rclpy.shutdown()
    return 0 if summary['stream_chain_pass'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
