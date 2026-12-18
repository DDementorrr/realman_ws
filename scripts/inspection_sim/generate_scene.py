#!/usr/bin/env python3
"""生成Gazebo巡检标识场景；真值文件只供事后评分。"""
import argparse
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def domain_pose(seed):
    rng = np.random.default_rng(seed)
    while True:
        xy = rng.uniform(-2., 2., 2)
        radius = np.linalg.norm(xy)
        if 1.55 <= radius <= 2.2:
            return xy, float(np.arctan2(-xy[1], -xy[0]) - np.pi/2)


def separated_domain_poses(seed, count):
    """在4m方形内生成朝向原点且彼此分离的目标域中心。"""
    rng = np.random.default_rng(seed)
    phase = rng.uniform(-np.pi, np.pi)
    radii = rng.uniform(1.65, 1.9, count)
    poses = []
    for index in range(count):
        angle = phase + 2 * np.pi * index / count + rng.uniform(-.12, .12)
        xy = radii[index] * np.array([np.cos(angle), np.sin(angle)])
        yaw = float(np.arctan2(-xy[1], -xy[0]) - np.pi / 2)
        poses.append((xy, yaw))
    return poses


def scene_box(world, name, xyz, size, yaw, color):
    model = ET.SubElement(world, 'model', name=name)
    ET.SubElement(model, 'static').text = 'true'
    ET.SubElement(model, 'pose').text = ' '.join(map(str, [*xyz, 0, 0, yaw]))
    link = ET.SubElement(model, 'link', name='box')
    for tag in ('collision', 'visual'):
        obj = ET.SubElement(link, tag, name=tag)
        ET.SubElement(ET.SubElement(ET.SubElement(obj, 'geometry'), 'box'), 'size').text = ' '.join(map(str, size))
        if tag == 'visual':
            mat = ET.SubElement(obj, 'material')
            ET.SubElement(mat, 'ambient').text = color
            ET.SubElement(mat, 'diffuse').text = color
    return dict(name=name, center=list(xyz), size=list(size), yaw=yaw)


def add_marker(world, out, dictionary, marker_id, x, y, z, domain_index, xy, yaw):
    marker = cv2.aruco.drawMarker(dictionary, marker_id, 500)
    texture = cv2.copyMakeBorder(marker, 50, 50, 50, 50, cv2.BORDER_CONSTANT, value=255)
    cv2.imwrite(str(out / f'id{marker_id}.png'), texture)
    model = ET.SubElement(world, 'model', name=f'marker_{marker_id}')
    ET.SubElement(model, 'static').text = 'true'
    tangent = np.array([np.cos(yaw), np.sin(yaw)])
    normal = np.array([-tangent[1], tangent[0]])
    world_xy = xy + x * tangent + y * normal
    ET.SubElement(model, 'pose').text = f'{world_xy[0]} {world_xy[1]} {z+.15} -1.5707963267948966 0 {yaw}'
    link = ET.SubElement(model, 'link', name='marker')

    def tile(name, tile_x, tile_y, size, color, height):
        vis = ET.SubElement(link, 'visual', name=name)
        ET.SubElement(vis, 'pose').text = f'{tile_x} {tile_y} {height} 0 0 0'
        box = ET.SubElement(ET.SubElement(vis, 'geometry'), 'box')
        ET.SubElement(box, 'size').text = f'{size} {size} .0001'
        mat = ET.SubElement(vis, 'material')
        ET.SubElement(mat, 'ambient').text = color
        ET.SubElement(mat, 'diffuse').text = color
        ET.SubElement(mat, 'specular').text = '0 0 0 1'

    tile('paper', 0, 0, .060, '1 1 1 1', .0001)
    bits = cv2.aruco.drawMarker(dictionary, marker_id, 6)
    for row in range(6):
        for col in range(6):
            if bits[row, col] == 0:
                tile(f'bit_{row}_{col}', (col-2.5)*.05/6,
                     (2.5-row)*.05/6, .05/6, '0 0 0 1', .0003)
    return dict(id=marker_id, domain_id=domain_index,
                center_base_m=[float(x), float(y), float(z)],
                normal_base=[0., 1., 0.], center_world_m=[*world_xy, z+.15],
                normal_world=[*normal, 0.], side_m=.05)


def generate_legacy(args):
    """保留case1-case4原有的随机数顺序与几何定义。"""
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    world_doc = ET.parse(ROOT/'src/realman_rm65/robot_gazebo/worlds/visual_box.sdf')
    world = world_doc.getroot().find('world')
    world.remove(world.find("model[@name='visual_box']"))
    if args.domain_seed is not None:
        world.find("plugin[@name='gz::sim::systems::Physics']/engine/filename").text = 'gz-physics-dartsim-plugin'
    rng = np.random.default_rng(args.seed)
    points = []
    while len(points) < args.count:
        point = rng.uniform([-.30, .35], [.30, .95])
        if all(np.linalg.norm(point-value) > .10 for value in points):
            points.append(point)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    ids = rng.choice(args.ids, args.count, replace=False)
    xy, yaw = (np.array([0., -.8]), 0.) if args.domain_seed is None else domain_pose(args.domain_seed)
    tangent = np.array([np.cos(yaw), np.sin(yaw)])
    normal = np.array([-tangent[1], tangent[0]])
    boxes = [scene_box(world, 'inspection_wall', [*(xy-.012*normal), .8],
                       [1., .02, 1.15], yaw, '1 1 1 1')]
    if args.low_obstacle:
        boxes.append(scene_box(world, 'low_obstacle', [*(.46*xy), .09],
                               [.23, .23, .18], yaw, '.65 .25 .12 1'))
    markers = []
    for marker_id, (x, z) in zip(ids, points):
        marker_id = int(marker_id)
        marker = cv2.aruco.drawMarker(dictionary, marker_id, 500)
        texture = cv2.copyMakeBorder(marker, 50, 50, 50, 50, cv2.BORDER_CONSTANT, value=255)
        cv2.imwrite(str(out/f'id{marker_id}.png'), texture)
        model = ET.SubElement(world, 'model', name=f'marker_{marker_id}')
        ET.SubElement(model, 'static').text = 'true'
        world_xy = xy + x*tangent
        ET.SubElement(model, 'pose').text = f'{world_xy[0]} {world_xy[1]} {z+.15} -1.5707963267948966 0 {yaw}'
        link = ET.SubElement(model, 'link', name='marker')
        def tile(name, tile_x, tile_y, size, color, height):
            visual = ET.SubElement(link, 'visual', name=name)
            ET.SubElement(visual, 'pose').text = f'{tile_x} {tile_y} {height} 0 0 0'
            box = ET.SubElement(ET.SubElement(visual, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = f'{size} {size} .0001'
            material = ET.SubElement(visual, 'material')
            ET.SubElement(material, 'ambient').text = color
            ET.SubElement(material, 'diffuse').text = color
            ET.SubElement(material, 'specular').text = '0 0 0 1'
        tile('paper', 0, 0, .060, '1 1 1 1', .0001)
        bits = cv2.aruco.drawMarker(dictionary, marker_id, 6)
        for row in range(6):
            for col in range(6):
                if bits[row, col] == 0:
                    tile(f'bit_{row}_{col}', (col-2.5)*.05/6,
                         (2.5-row)*.05/6, .05/6, '0 0 0 1', .0003)
        markers.append(dict(id=marker_id, center_base_m=[float(x), -.8, float(z)],
                            normal_base=[0., 1., 0.], center_world_m=[*world_xy, z+.15],
                            normal_world=[*normal, 0.], side_m=.05))
    world_doc.write(out/'scene.sdf', encoding='utf-8', xml_declaration=True)
    (out/'truth_scoring_only.json').write_text(json.dumps(dict(seed=args.seed,
        domain_seed=args.domain_seed, domain_center_world_xy_m=xy.tolist(),
        scope='scene generation and post-run scoring only; not a perception input',
        patch_base_m=dict(x=[-.3,.3],y=-.8,z=[.35,.95]), markers=markers), indent=2)+'\n')
    if args.domain_seed is not None:
        (out/'collision_map.json').write_text(json.dumps(dict(frame='world', boxes=boxes), indent=2)+'\n')
    print(out/'scene.sdf')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seed', type=int, default=20261112)
    parser.add_argument('--count', type=int, choices=(4, 5), default=5)
    parser.add_argument('--ids', type=int, nargs='+')
    parser.add_argument('--domain-seed', type=int)
    parser.add_argument('--domains', type=int, choices=(2, 3),
                        help='多目标域模式；每域随机生成4或5个目标')
    parser.add_argument('--low-obstacle', action='store_true')
    args = parser.parse_args()
    if args.ids is None:
        args.ids = list(range(50)) if args.domains is not None else [0, 2, 8, 14, 15]
    if any(not 0 <= value < 50 for value in args.ids) or len(set(args.ids)) != len(args.ids):
        parser.error('IDs must be unique values in DICT_4X4_50')
    if args.domains is None and len(args.ids) < args.count:
        parser.error('Need count distinct IDs in DICT_4X4_50')
    if args.domains is not None and args.domain_seed is None:
        parser.error('--domains requires --domain-seed')
    if args.domains is None:
        generate_legacy(args)
        return

    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    world_doc = ET.parse(ROOT/'src/realman_rm65/robot_gazebo/worlds/visual_box.sdf')
    world = world_doc.getroot().find('world')
    world.remove(world.find("model[@name='visual_box']"))
    if args.domain_seed is not None:
        world.find("plugin[@name='gz::sim::systems::Physics']/engine/filename").text = 'gz-physics-dartsim-plugin'

    point_rng = np.random.default_rng(args.seed)
    if args.domains is None:
        xy, yaw = (np.array([0., -.8]), 0.) if args.domain_seed is None else domain_pose(args.domain_seed)
        target_counts = [args.count]
        poses = [(xy, yaw)]
        domain_z_centers = [None]
    else:
        poses = separated_domain_poses(args.domain_seed, args.domains)
        target_counts = point_rng.integers(4, 6, size=args.domains).tolist()
        # 各域使用独立高度带，域内总高度跨度不超过0.2m。
        band_centers = np.linspace(.48, .88, args.domains)
        domain_z_centers = [float(value + point_rng.uniform(-.025, .025)) for value in band_centers]

    if sum(target_counts) > len(args.ids):
        parser.error('Not enough unique marker IDs for all target domains')
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    all_ids = point_rng.choice(args.ids, sum(target_counts), replace=False).astype(int).tolist()
    boxes = []
    truth_domains = []
    marker_truth = []
    id_offset = 0
    for domain_index, ((xy, yaw), count) in enumerate(zip(poses, target_counts), start=1):
        tangent = np.array([np.cos(yaw), np.sin(yaw)])
        normal = np.array([-tangent[1], tangent[0]])
        wall_offset = .35 if args.domains else .012
        wall = scene_box(world, f'inspection_wall_{domain_index}' if args.domains else 'inspection_wall',
                         [*(xy-wall_offset*normal), .8], [1., .02, 1.15], yaw, '1 1 1 1')
        boxes.append(wall)
        if args.low_obstacle and domain_index == 1:
            boxes.append(scene_box(world, 'low_obstacle', [*(.46*xy), .09], [.23, .23, .18], yaw, '.65 .25 .12 1'))
        points = []
        if args.domains:
            # 保留旧位置采样的随机数消耗，避免更改后续域高度及场景复现序列。
            legacy_points = []
            while len(legacy_points) < count:
                local_xy = point_rng.uniform([-.30, -.30], [.30, .30])
                if all(np.linalg.norm(local_xy - existing) > .10 for existing in legacy_points):
                    legacy_points.append(local_xy)

            # 目标在墙面切向均匀铺开，墙法向固定到朝向巡检区域的一侧。
            tangent_offsets = np.linspace(-.34, .34, count)
            points = [np.array([offset, -.338]) for offset in tangent_offsets]
        else:
            while len(points) < count:
                local_xy = point_rng.uniform([-.30, .35], [.30, .95])
                if all(np.linalg.norm(local_xy - existing) > .10 for existing in points):
                    points.append(local_xy)
        marker_ids = all_ids[id_offset:id_offset + count]
        id_offset += count
        z_center = domain_z_centers[domain_index - 1]
        if args.domains:
            # 不同高度交错，降低相邻标签在斜视投影中的重叠概率。
            height_offsets = np.array([-.08, .08, -.08, .08, 0.])[:count]
            zs = z_center + height_offsets
            # 消耗与旧版本相同的随机数，保持后续域的高度中心序列一致。
            point_rng.uniform(z_center - .10, z_center + .10, count)
        else:
            zs = point_rng.uniform(.35, .95, count)
        domain_markers = []
        for marker_id, local_point, z in zip(marker_ids, points, zs):
            x, y = (float(local_point[0]), float(local_point[1])) if args.domains else (float(local_point[0]), 0.)
            marker_z = float(z) if args.domains else float(local_point[1])
            item = add_marker(world, out, dictionary, marker_id, x, y, marker_z,
                              domain_index, xy, yaw)
            if args.domains is None:
                item['center_base_m'] = [x, -.8, marker_z]
            marker_truth.append(item)
            domain_markers.append(marker_id)
        domain_truth = dict(domain_id=domain_index, center_world_xy_m=xy.tolist(),
                            wall_yaw_rad=yaw, marker_ids=domain_markers,
                            target_count=count,
                            target_xy_offset_bounds_m=([[-.34, .34], [-.338, -.338]]
                                                       if args.domains else [[-.30, .30], [0.35, .95]]),
                            target_height_bounds_world_m=[float(np.min(zs)+.15),
                                                          float(np.max(zs)+.15)])
        if args.domains:
            domain_truth.update(target_wall_plane_offset_m=.012,
                                minimum_target_center_spacing_m=float(
                                    np.min(np.diff(np.linspace(-.34, .34, count)))))
        truth_domains.append(domain_truth)

    world_doc.write(out/'scene.sdf', encoding='utf-8', xml_declaration=True)
    truth = dict(schema_version=2 if args.domains else 1, seed=args.seed,
        domain_seed=args.domain_seed, domains=truth_domains,
        domain_center_world_xy_m=truth_domains[0]['center_world_xy_m'],
        scope='scene generation and post-run scoring only; not a perception or planning input',
        patch_base_m=dict(x=[-.3,.3], y=-.8, z=[.35,.95]), markers=marker_truth)
    (out/'truth_scoring_only.json').write_text(json.dumps(truth, indent=2)+'\n')
    if args.domain_seed is not None:
        (out/'collision_map.json').write_text(json.dumps(dict(frame='world', boxes=boxes), indent=2)+'\n')
    print(out/'scene.sdf')


if __name__ == '__main__':
    main()
