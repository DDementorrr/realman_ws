#!/usr/bin/env python3
"""生成随机Gazebo标识码墙，真值单独存放，只用于事后评分。"""
import argparse
import json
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


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--seed', type=int, default=20261112)
    p.add_argument('--count', type=int, choices=(4, 5), default=5)
    p.add_argument('--ids', type=int, nargs='+', default=[0, 2, 8, 14, 15])
    p.add_argument('--domain-seed', type=int)
    p.add_argument('--low-obstacle', action='store_true')
    args = p.parse_args()
    if len(set(args.ids)) < args.count or any(not 0 <= i < 50 for i in args.ids):
        p.error('Need count distinct IDs in DICT_4X4_50')
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    world = ET.parse(ROOT/'src/realman_rm65/robot_gazebo/worlds/visual_box.sdf')
    w = world.getroot().find('world')
    w.remove(w.find("model[@name='visual_box']"))
    if args.domain_seed is not None:
        w.find("plugin[@name='gz::sim::systems::Physics']/engine/filename").text = 'gz-physics-dartsim-plugin'
    # 参照历史墙的大致方位：基座系y=-0.80m，在0.6×0.6m区域随机放码。
    # 点位及ID组合独立于实机记录，不能把此场景称为历史现场精确复现。
    rng = np.random.default_rng(args.seed)
    points = []
    while len(points) < args.count:
        xz = rng.uniform([-.30, .35], [.30, .95])
        if all(np.linalg.norm(xz-v) > .10 for v in points):
            points.append(xz)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    ids = rng.choice(args.ids, args.count, replace=False)
    xy, yaw = (np.array([0., -.8]), 0.) if args.domain_seed is None else domain_pose(args.domain_seed)
    tangent = np.array([np.cos(yaw), np.sin(yaw)])
    normal = np.array([-tangent[1], tangent[0]])
    boxes = [scene_box(w, 'inspection_wall', [*(xy-.012*normal), .8], [1., .02, 1.15], yaw, '1 1 1 1')]
    if args.low_obstacle:
        boxes.append(scene_box(w, 'low_obstacle', [*(.46*xy), .09], [.23, .23, .18], yaw, '.65 .25 .12 1'))
    truth = []
    for mid, (x, z) in zip(ids, points):
        mid = int(mid)
        marker = cv2.aruco.drawMarker(dictionary, mid, 500)
        texture = cv2.copyMakeBorder(marker, 50, 50, 50, 50, cv2.BORDER_CONSTANT, value=255)
        path = out/f'id{mid}.png'
        cv2.imwrite(str(path), texture)
        model = ET.SubElement(w, 'model', name=f'marker_{mid}')
        ET.SubElement(model, 'static').text = 'true'
        # 基座在世界系抬高0.15m，码面局部+Z朝向机械臂（基座+Y）。
        world_xy = xy + x*tangent
        ET.SubElement(model, 'pose').text = f'{world_xy[0]} {world_xy[1]} {z+.15} -1.5707963267948966 0 {yaw}'
        link = ET.SubElement(model, 'link', name='marker')
        def tile(name, x, y, size, color, height):
            vis = ET.SubElement(link, 'visual', name=name)
            ET.SubElement(vis, 'pose').text = f'{x} {y} {height} 0 0 0'
            box = ET.SubElement(ET.SubElement(vis, 'geometry'), 'box')
            ET.SubElement(box, 'size').text = f'{size} {size} .0001'
            mat = ET.SubElement(vis, 'material')
            ET.SubElement(mat, 'ambient').text = color
            ET.SubElement(mat, 'diffuse').text = color
            ET.SubElement(mat, 'specular').text = '0 0 0 1'
        tile('paper', 0, 0, .060, '1 1 1 1', .0001)
        # 以黑色几何格避开WSL/Ogre纹理故障，真实渲染，不向检测器直接输入贴图。
        bits = cv2.aruco.drawMarker(dictionary, mid, 6)
        for row in range(6):
            for col in range(6):
                if bits[row, col] == 0:
                    tile(f'bit_{row}_{col}', (col-2.5)*.05/6,
                         (2.5-row)*.05/6, .05/6, '0 0 0 1', .0003)
        truth.append(dict(id=mid, center_base_m=[float(x), -.8, float(z)],
                          normal_base=[0., 1., 0.], center_world_m=[*world_xy, z+.15],
                          normal_world=[*normal, 0.], side_m=.05))
    world.write(out/'scene.sdf', encoding='utf-8', xml_declaration=True)
    (out/'truth_scoring_only.json').write_text(json.dumps(dict(seed=args.seed,
        domain_seed=args.domain_seed, domain_center_world_xy_m=xy.tolist(),
        scope='scene generation and post-run scoring only; not a perception input',
        patch_base_m=dict(x=[-.3,.3],y=-.8,z=[.35,.95]), markers=truth), indent=2)+'\n')
    if args.domain_seed is not None:
        (out/'collision_map.json').write_text(json.dumps(dict(frame='world', boxes=boxes), indent=2)+'\n')
    print(out/'scene.sdf')


if __name__ == '__main__':
    main()
