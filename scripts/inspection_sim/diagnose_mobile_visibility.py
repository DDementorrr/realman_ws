#!/usr/bin/env python3
"""复算正式历史记录已保存帧的投影、原始解码及深度证据。"""
import argparse
import json
from pathlib import Path
import sys

import cv2
import numpy as np

from visual_recovery_geometry import overlap_fraction, project_marker, visibility


def read(path):
    return json.loads(path.read_text())


def json_value(value):
    if isinstance(value, np.ndarray):
        return value.tolist()
    return value.item()


def origin_observations(run):
    return {int(row['id']): row for path in sorted(run.glob('origin_pnp_best_id*.json'))
            for row in (read(path)['observation'],)}


def footprint_depth(depth, projection):
    if projection is None:
        return None
    h, w = depth.shape
    if not np.all(np.abs(projection['polygon']) < 1e6):
        return None
    mask = np.zeros((h, w), np.uint8)
    cv2.fillConvexPoly(mask, np.rint(projection['polygon']).astype(np.int32), 1)
    values = depth[(mask > 0) & np.isfinite(depth) & (depth > .03) & (depth < 3.)]
    if values.size == 0:
        return dict(pixels=0)
    return dict(pixels=int(values.size),
                p10_m=float(np.quantile(values, .10)), median_m=float(np.median(values)),
                p90_m=float(np.quantile(values, .90)),
                much_closer_fraction=float(np.mean(values < projection['z_range_m'][0] - .025)))


def replay_filters(polygon, depth, intrinsics, distortion):
    """用保存角点和无损深度复算；旧日志的在线筛选结果仍按原证据标记。"""
    marker_corners = np.array([[-.025,.025,0],[.025,.025,0],
                               [.025,-.025,0],[-.025,-.025,0]], np.float32)
    valid, rotation, translation = cv2.solvePnP(marker_corners, polygon, intrinsics, distortion)
    if not valid:
        return dict(pnp='solve_failed', depth='not_evaluated')
    reprojected, _ = cv2.projectPoints(marker_corners, rotation, translation,
                                      intrinsics, distortion)
    reproj = float(np.sqrt(np.mean(np.sum((reprojected.reshape(4,2) - polygon)**2, axis=1))))
    if reproj > 1.5:
        return dict(pnp='reprojection_rejected', reprojection_px=reproj, depth='not_evaluated')
    center = polygon.mean(axis=0)
    mask = np.zeros(depth.shape, np.uint8)
    cv2.fillConvexPoly(mask, np.rint(polygon*.65 + center*.35).astype(np.int32), 1)
    yy, xx = np.where((mask > 0) & np.isfinite(depth) & (depth > .03) & (depth < 3.))
    z = depth[yy, xx]
    if z.size:
        keep = np.abs(z - np.median(z)) < .025
        xx, yy, z = xx[keep], yy[keep], z[keep]
    result = dict(pnp='passed', reprojection_px=reproj, depth='insufficient_samples',
                  depth_samples=int(z.size))
    if z.size < 25:
        return result
    fx, fy = intrinsics[0, 0], intrinsics[1, 1]
    cx, cy = intrinsics[:2, 2]
    points = np.column_stack(((xx-cx)*z/fx, (yy-cy)*z/fy, z))
    mean = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - mean, full_matrices=False)
    normal = vt[-1]
    ray = np.array([(center[0]-cx)/fx, (center[1]-cy)/fy, 1.])
    distance = float(normal @ mean / (normal @ ray))
    error = float(np.linalg.norm(distance*ray - translation.ravel()))
    result.update(depth='passed' if error <= .08 else 'pnp_disagreement',
                  depth_m=distance, pnp_depth_error_m=error)
    return result


def frame_evidence(run, path, mid, observed, output):
    frame = read(path)
    depth = np.load(run/frame['files']['depth_raw'], allow_pickle=False).astype(np.float64, copy=False)
    image = cv2.imread(str(run/frame['files']['rgb']))
    intrinsics, distortion = np.asarray(frame['K']), np.asarray(frame['D'])
    camera = np.asarray(frame['world_from_base_at_image']) @ np.asarray(frame['Tbc'])
    projected = visibility(mid, observed, camera, intrinsics, distortion, depth.shape)
    candidate_raw = next((row for row in frame['aruco_detections'] if row['id'] == mid), None)
    detected = {}
    for item in frame['aruco_detections']:
        other = item['id']
        polygon = np.asarray(item['corners_px'], dtype=np.float32)
        center = polygon.mean(axis=0)
        marker = project_marker(observed[other]['marker_world'], camera, intrinsics,
                                distortion, depth.shape) if other in observed else None
        z = item.get('position_camera_m', [None]*3)[2]
        detected[other] = dict(z_pnp_m=z, measured_corners_px=polygon,
                               origin_projection=marker,
                               recomputed_arrival_filters=replay_filters(
                                   polygon, depth, intrinsics, distortion),
                               recorded_depth_at_center_m=float(depth[round(center[1]),round(center[0])]),
                               overlap_with_target_from_observed_corners=(
                                   overlap_fraction(projected, polygon) if projected else None))
        cv2.polylines(image, [np.rint(polygon).astype(np.int32)], True, (20, 255, 100), 2)
        cv2.putText(image, str(other), tuple(center.astype(int)),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (20, 255, 100), 2)
    if projected is not None and np.all(np.abs(projected['polygon']) < 1e6):
        cv2.polylines(image, [np.rint(projected['polygon']).astype(np.int32)], True, (255, 30, 240), 2)
        cv2.putText(image, f'origin ID{mid} z={projected["z_m"]:.3f}m',
                    (10, 60), cv2.FONT_HERSHEY_SIMPLEX, .7, (255, 30, 240), 2)
    for other in (projected or {}).get('foreground', []):
        front = project_marker(observed[other['id']]['marker_world'], camera, intrinsics,
                               distortion, depth.shape)
        cv2.polylines(image, [np.rint(front['polygon']).astype(np.int32)], True, (0, 185, 255), 1)
    name = f'{run.parent.name}-{path.stem}-predict{mid}.png'
    if not cv2.imwrite(str(output/name), image):
        raise OSError(name)
    selected = frame.get('observation', {})
    return dict(case=run.parent.name, frame=str(path), rgb=str(run/frame['files']['rgb']),
                depth=str(run/frame['files']['depth_raw']), overlay=name, target_id=mid,
                rgb_stamp_s=frame['stamp_s'],
                depth_delta_s=frame['depth_stamp_s']-frame['stamp_s'],
                joint_delta_s=frame['joint_stamp_s']-frame['stamp_s'],
                image_time_tf_recorded=True, raw_decoded=bool(candidate_raw),
                rgbd_pnp_online=('accepted' if selected.get('id') == mid else 'unknown'),
                pnp_and_depth_filter=('passed' if selected.get('id') == mid else
                                      'unknown' if candidate_raw else 'no_raw_decode_in_saved_frame'),
                projected=projected, foreground_raw_detections=detected,
                raw_depth_in_predicted_quad=footprint_depth(depth, projected))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('historical_matrix', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.mkdir()
    rows = []
    skipped = 0
    for case in sorted(args.historical_matrix.glob('dev-3104-*')):
        run = case/'run'
        observed = origin_observations(run)
        compare_paths = [*sorted(run.glob('id*_photo.json')),
                         *sorted(run.glob('id*_rejected*.json')),
                         *(run/f'id{mid}_remeasure.json' for mid in (8, 38, 45))]
        for path in compare_paths:
            mid = int(path.stem.split('_')[0][2:])
            if mid in observed and path.is_file():
                if 'depth_raw' not in read(path)['files']:
                    skipped += 1
                    continue
                rows.append(frame_evidence(run, path, mid, observed, args.output))
        failure = run/'id45_arrival_probe_rejected.json'
        if failure.is_file():
            rows.append(frame_evidence(run, failure, 38, observed, args.output))
    (args.output/'frames.json').write_text(json.dumps(rows, default=json_value, indent=2)+'\n')
    if skipped:
        print(f'{skipped} 帧按关键帧策略省略了原始深度。需完整复算时使用 --depth-recording all 的记录。',
              file=sys.stderr)


if __name__ == '__main__':
    main()
