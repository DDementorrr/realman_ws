#!/usr/bin/env python3
"""Live distortion-aware ArUco observations only. Never commands the arm.

All markers are visualized in camera optical coordinates. Only explicitly
confirmed marker dimensions can be published to the optional panel input.
"""
import argparse
import json
import time
from collections import deque
from pathlib import Path

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from geometry_msgs.msg import PoseStamped
from rclpy.qos import qos_profile_sensor_data
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--seconds', type=float, default=30,
                   help='0 means run until interrupted')
    p.add_argument('--dictionary', default='DICT_4X4_50')
    p.add_argument('--size-m', type=float, default=0.05)
    p.add_argument('--confirmed-id', type=int, action='append', default=[])
    p.add_argument('--panel-id', type=int, default=14)
    p.add_argument('--publish-panel-target', action='store_true',
                   help='observation topic only; do not start automatic task nodes')
    a = p.parse_args()
    if not (0 < a.size_m < 1):
        p.error('invalid black square side length')
    a.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    n = rclpy.create_node('commissioning_aruco')
    bridge = CvBridge()
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, a.dictionary))
    params = cv2.aruco.DetectorParameters_create()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    h = a.size_m / 2
    points = np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]], np.float64)
    depths = deque(maxlen=20)
    state = {'info': None, 'color': None, 'last_stamp': None}
    records, last_by_id, counts = [], {}, {}
    pub = n.create_publisher(Image, '/commissioning/aruco/image', 2)
    report_pub = n.create_publisher(String, '/commissioning/aruco/observations', 10)
    target_pub = n.create_publisher(PoseStamped, '/inspection/adapter/target_pose', 10)
    pose_pubs = {}

    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    subs = [n.create_subscription(CameraInfo, '/camera/color/camera_info',
                lambda m: state.update(info=m), qos_profile_sensor_data),
            n.create_subscription(Image, '/camera/color/image_raw',
                lambda m: state.update(color=m), qos_profile_sensor_data),
            n.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw',
                lambda m: depths.append(m), qos_profile_sensor_data)]

    start = time.monotonic()
    try:
        while rclpy.ok() and (a.seconds == 0 or time.monotonic()-start < a.seconds):
            rclpy.spin_once(n, timeout_sec=0.02)
            m, info = state['color'], state['info']
            if m is None or info is None or stamp(m) == state['last_stamp']:
                continue
            # Permit bounded time for the matching aligned frame to arrive.
            age = n.get_clock().now().nanoseconds*1e-9 - stamp(m)
            if age < 0.12 and not any(abs(stamp(d)-stamp(m)) < 0.02 for d in depths):
                continue
            state['last_stamp'] = stamp(m)
            if not 0 <= age < 0.5:
                continue
            if info.distortion_model != 'plumb_bob' or (m.width,m.height)!=(info.width,info.height):
                raise RuntimeError('CameraInfo model/dimensions unsupported or mismatched')
            K = np.array(info.k).reshape(3,3)
            D = np.array(info.d)
            im = bridge.imgmsg_to_cv2(m, 'bgr8')
            corners, ids, _ = cv2.aruco.detectMarkers(im, dictionary, parameters=params)
            aligned = min(depths, key=lambda d: abs(stamp(d)-stamp(m))) if depths else None
            dt = abs(stamp(aligned)-stamp(m)) if aligned is not None else None
            depth = None
            if dt is not None and dt < 0.02 and aligned.encoding == '16UC1' and (aligned.width,aligned.height)==(m.width,m.height):
                depth = bridge.imgmsg_to_cv2(aligned, 'passthrough')
            observations = []
            if ids is not None:
                cv2.aruco.drawDetectedMarkers(im, corners, ids)
                for corner, identity in zip(corners, ids.flatten()):
                    mid = int(identity)
                    pixel = corner.reshape(4,2).astype(np.float64)
                    # Square planar PnP: keep both branches in diagnostics; no
                    # single-frame orientation is treated as unambiguous truth.
                    ok, rvecs, tvecs, _ = cv2.solvePnPGeneric(points, pixel, K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
                    candidates = []
                    for rv,tv in zip(rvecs,tvecs):
                        R = cv2.Rodrigues(rv)[0]
                        if np.min((points @ R.T + tv.reshape(3))[:,2]) <= 0:
                            continue
                        projected = cv2.projectPoints(points,rv,tv,K,D)[0].reshape(4,2)
                        error = float(np.sqrt(np.mean(np.sum((projected-pixel)**2,axis=1))))
                        candidates.append((error,rv,tv))
                    if not ok or not candidates:
                        continue
                    candidates.sort(key=lambda x:x[0])
                    error,rv,tv = candidates[0]
                    xyz = tv.reshape(3)
                    R = Rotation.from_rotvec(rv.reshape(3))
                    center = pixel.mean(axis=0)
                    depth_xyz, valid_fraction, depth_error = None, None, None
                    if depth is not None:
                        u,v = np.rint(center).astype(int)
                        patch = depth[max(0,v-2):v+3,max(0,u-2):u+3]
                        valid = (patch > 0) & (patch < 65535)
                        valid_fraction = float(valid.mean()) if patch.size else 0
                        if valid.any():
                            z = float(np.median(patch[valid])) / 1000
                            ray = cv2.undistortPoints(center.reshape(1,1,2),K,D).reshape(2)
                            depth_xyz = [float(ray[0]*z),float(ray[1]*z),z]
                            depth_error = float(np.linalg.norm(np.array(depth_xyz)-xyz))
                    confirmed = mid in a.confirmed_id
                    row = dict(id=mid, dictionary=a.dictionary, side_m=a.size_m,
                        size_confirmed=confirmed, stamp_s=stamp(m), frame=m.header.frame_id,
                        xyz_m=xyz.tolist(), quaternion_xyzw=R.as_quat().tolist(),
                        rpy_rad=R.as_euler('xyz').tolist(), reprojection_rms_px=error,
                        branch_rms_px=[x[0] for x in candidates],
                        corners_px=pixel.tolist(), aligned_stamp_difference_s=dt,
                        depth_xyz_m=depth_xyz, depth_valid_fraction=valid_fraction,
                        pnp_depth_distance_m=depth_error)
                    row['observation_pass'] = bool(confirmed and error<2 and depth_error is not None
                        and depth_error<max(0.03,0.05*xyz[2]) and valid_fraction>=0.5)
                    counts[mid] = counts.get(mid,0)+1
                    last_by_id[mid] = row
                    observations.append(row)
                    pose = PoseStamped(); pose.header=m.header
                    pose.pose.position.x,pose.pose.position.y,pose.pose.position.z=map(float,xyz)
                    q=R.as_quat()
                    pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w=map(float,q)
                    if mid not in pose_pubs:
                        pose_pubs[mid]=n.create_publisher(PoseStamped,f'/commissioning/aruco/id_{mid}/pose',10)
                    pose_pubs[mid].publish(pose)
                    if a.publish_panel_target and mid==a.panel_id and row['observation_pass']:
                        target_pub.publish(pose)
                    cv2.drawFrameAxes(im,K,D,rv,tv,0.025)
                    label=f'ID {mid} ({"50mm confirmed" if confirmed else "50mm ASSUMED"})'
                    u,v=np.rint(pixel[0]).astype(int)
                    cv2.putText(im,label,(max(0,u-10),max(15,v-18)),cv2.FONT_HERSHEY_SIMPLEX,0.4,(0,255,255),1)
                    cv2.putText(im,f'xyz={xyz[0]:+.3f},{xyz[1]:+.3f},{xyz[2]:.3f}m rms={error:.2f}px',
                        (max(0,u-10),max(28,v-5)),cv2.FONT_HERSHEY_SIMPLEX,0.35,(0,255,255),1)
            annotated=bridge.cv2_to_imgmsg(im,'bgr8');annotated.header=m.header;pub.publish(annotated)
            report_pub.publish(String(data=json.dumps(observations)))
            records.extend(observations)
            if observations:
                cv2.imwrite(str(a.output/'aruco_annotated.png'),im)
            if len(records)>10000:
                records=records[-10000:]
    except KeyboardInterrupt:
        pass
    finally:
        summary=dict(dictionary=a.dictionary,side_m=a.size_m,confirmed_ids=a.confirmed_id,
            elapsed_s=time.monotonic()-start,counts=counts,last_by_id=last_by_id,
            coordinate_definition='camera color optical: x right, y down, z forward; marker center; OpenCV marker x right, y up',
            limitation='PnP/depth consistency only; no independent surveyed ground truth. Unconfirmed sizes provisional. Planar orientation ambiguity retained.')
        (a.output/'aruco_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        (a.output/'aruco_observations.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in records))
        print(json.dumps(summary,indent=2))
        n.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__=='__main__':
    main()
