#!/usr/bin/env python3
"""用仿真记录回看启动视场与各域朝向。只在离线制图时使用场景真值。"""
import argparse
import json
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import font_manager
from matplotlib.transforms import ScaledTranslation
from PIL import Image


def read(path):
    return json.loads(path.read_text())


def camera_pose(frame):
    return np.array(frame['world_from_base_at_image']) @ np.array(frame['Tbc'])


def project(marker, camera, k, width, height):
    """只统计正面、整码落在图像内的投影。几何视场不保证解码。"""
    normal = np.array(marker['normal_world'])
    center = np.array(marker['center_world_m'])
    if (camera[:3, 3] - center) @ normal <= 0:
        return None
    tangent = np.cross(normal, [0., 0., 1.])
    half = marker['side_m'] / 2
    corners = [center + half * (x*tangent + [0, 0, z])
               for x, z in [(-1, -1), (1, -1), (1, 1), (-1, 1)]]
    optical = (np.array(corners) - camera[:3, 3]) @ camera[:3, :3]
    if (optical[:, 2] <= 0).any():
        return None
    uvw = optical @ k.T
    uv = uvw[:, :2] / uvw[:, 2:]
    if (uv < 0).any() or (uv >= [width, height]).any():
        return None
    return uv


def accepted(frame):
    return {int(key) for key, stage in frame['vision_stages'].items()
            if stage.get('pnp') == 'passed' and stage.get('depth') == 'passed'}


def render(scene, run, output):
    truth = read(scene / 'truth_scoring_only.json')
    walls = {box['name']: box for box in read(scene / 'collision_map.json')['boxes']}
    home = read(run / 'home_start.json')
    camera = camera_pose(home)
    k = np.array(home['K'])
    rgb = Image.open(run / 'home_start_rgb.png').convert('RGB')
    width, height = rgb.size
    decoded = {int(d['id']) for d in home['aruco_detections']}
    passed = accepted(home)
    # 主点可能偏离中心，水平和垂直两侧分别计算。俯视图取成像中心行的边界射线。
    def field(size, focal, center):
        return np.degrees(np.arctan2([center, size-center], focal)).sum()

    hfov = field(width, k[0, 0], k[0, 2])
    vfov = field(height, k[1, 1], k[1, 2])
    origin = camera[:2, 3]
    axis = camera[:2, 2]
    bearing = np.degrees(np.arctan2(axis[1], axis[0]))
    frames = [(f, read(f)) for f in sorted(run.glob('origin_pnp_best_*.json'))
              if f.with_name(f.stem + '_rgb.png').is_file()]
    summary = read(run / 'summary.json')
    scanned = sorted(summary['origin_ids'])
    palette = ['#007e76', '#a56305', '#305bbb']
    ink = '#142c44'
    for path in font_manager.findSystemFonts():
        if Path(path).name.lower() in ('msyh.ttc', 'notosanscjk-regular.ttc', 'wqy-zenhei.ttc'):
            font_manager.fontManager.addfont(path)
            plt.rcParams['font.family'] = font_manager.FontProperties(fname=path).get_name()
            break
    plt.rcParams.update({'axes.unicode_minus': False, 'text.color': ink,
                         'axes.labelcolor': ink, 'axes.titlecolor': ink})
    fig = plt.figure(figsize=(15, 9), facecolor='#f5f8fa')
    grid = fig.add_gridspec(3, 2, width_ratios=[1.14, 1], height_ratios=[1, 1, 1],
                            left=.06, right=.98, top=.855, bottom=.09, hspace=.42, wspace=.13)
    fig.text(.048, .94, '多域巡检   /   启动视野与原点扫描', fontsize=23, weight='bold')
    fig.text(.05, .89, f'启动帧   解码 {len(decoded)}   ·   深度与 PnP 通过 {len(passed)}     |     原点转动扫描   {len(scanned)} / {len(truth["markers"])}     |     视场   {hfov:.1f}° × {vfov:.1f}°', fontsize=13)
    plan = fig.add_subplot(grid[:, 0], aspect='equal')
    plan.set(xlim=(-2.65, 2.65), ylim=(-2.55, 2.55), xlabel='世界 X  (m)', ylabel='世界 Y  (m)')
    plan.grid(color='#e4eaf0')
    plan.set_axisbelow(True)
    for edge in plan.spines.values():
        edge.set_color('#ccd6e0')
    limit = 3.65
    ends = []
    for u in (0, width):
        ray = camera[:3, :3] @ np.linalg.solve(k, [u, k[1, 2], 1.])
        end = origin + limit * ray[:2]
        ends.append(end)
        plan.plot(*np.array([origin, end]).T, '--', color='#db5547', lw=1.5)
    plan.fill(*np.array([origin, *ends]).T, color='#fce4d7', alpha=.65)
    plan.annotate('', origin + .95*axis, origin, arrowprops=dict(arrowstyle='->', lw=2, color='#c64234'))
    plan.scatter(*origin, color='#c64234', s=50, zorder=5)
    plan.scatter(0, 0, marker='+', color=ink, s=95, zorder=6)
    plan.text(.12, .25, '启动光心', color='#b43b2f')
    plan.text(-.2, .03, '底盘原点', ha='right')
    plan.text(-.12, -.94, f'光轴 {bearing:.1f}°', color='#b43b2f', ha='right')
    plan.set_title('箭头为码面法线    ·    浅橙区域为启动帧中心行视野', loc='left', fontsize=12, pad=15)
    image_ax = fig.add_subplot(grid[:2, 1])
    image_ax.imshow(rgb)
    projected = {}
    for i, domain in enumerate(truth['domains']):
        number = domain['domain_id']
        color = palette[i]
        wall = walls[f'inspection_wall_{number}']
        normal = np.array([-np.sin(wall['yaw']), np.cos(wall['yaw'])])
        tangent = np.array([normal[1], -normal[0]])
        center = np.array(wall['center'][:2])
        ends = center + np.outer([-.5, .5], tangent)*wall['size'][0]
        plan.plot(*ends.T, color=color, lw=6, alpha=.4)
        yaw = np.degrees(np.arctan2(normal[1], normal[0]))
        plan.text(*(center + .86*normal), f'域 {number}    {yaw:.1f}°', color=color,
                  fontsize=12, weight='bold', ha='center')
        for marker in truth['markers']:
            if marker['domain_id'] != number:
                continue
            mid = int(marker['id'])
            point = np.array(marker['center_world_m'][:2])
            plan.annotate('', point + .26*normal, point,
                          arrowprops=dict(color=color, arrowstyle='-|>', lw=1.6))
            plan.text(*(point - .15*normal), str(mid), color=color, ha='center',
                      va='center', fontsize=10, weight='bold')
            pixels = project(marker, camera, k, width, height)
            if pixels is None:
                continue
            projected[mid] = pixels.tolist()
            line_color = '#04ffab' if mid in passed else '#ffc342' if mid in decoded else '#e46764'
            image_ax.plot(*np.vstack([pixels, pixels[0]]).T, color=line_color, lw=1.4)
            image_ax.text(*pixels.mean(axis=0), str(mid), va='bottom', ha='center',
                          transform=image_ax.transData + ScaledTranslation(
                              0, .12, fig.dpi_scale_trans), color=line_color,
                          bbox=dict(facecolor=ink, edgecolor='none', pad=2))
    image_ax.set_axis_off()
    image_ax.set_title('Gazebo 启动帧    ·    绿框通过复核    黄框仅解码    红框仅投影', fontsize=12, pad=10)
    strips = grid[2, 1].subgridspec(1, len(truth['domains']), wspace=.08)
    frame_names = []
    for i, domain in enumerate(truth['domains']):
        ids = set(domain['marker_ids'])
        panel = fig.add_subplot(strips[i])
        panel.set_axis_off()
        if not frames:
            panel.set_title(f"域 {domain['domain_id']} 无关键帧")
            continue
        path, frame = max(frames, key=lambda pair: len(ids & accepted(pair[1])))
        matches = [d['corners_px'] for d in frame['aruco_detections'] if d['id'] in ids]
        if not matches:
            panel.set_title(f"域 {domain['domain_id']} 无检出")
            continue
        frame_names.append(path.name)
        photo = Image.open(path.with_name(path.stem+'_rgb.png')).convert('RGB')
        corners = np.vstack(matches)
        cx, cy = (corners.min(axis=0) + corners.max(axis=0))/2
        r = max(np.ptp(corners, axis=0))*.7
        panel.imshow(photo.crop(tuple(map(round, (cx-r, cy-r, cx+r, cy+r)))))
        panel.set_title(f"域 {domain['domain_id']}   {len(ids & accepted(frame))}/{len(ids)}", color=palette[i], weight='bold')
    fig.text(.57, .055, '原点扫描关键帧裁剪    /    数字为该帧通过复核的目标数', fontsize=11)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=155)
    plt.close(fig)
    return dict(camera_origin_world=camera[:3, 3].tolist(), bearing_deg=bearing,
                horizontal_fov_deg=hfov, vertical_fov_deg=vfov, projected_ids=sorted(projected),
                decoded_ids=sorted(decoded), validated_ids=sorted(passed), scanned_ids=scanned,
                detail_frames=frame_names)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('scene', type=Path)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(render(args.scene, args.run, args.output), ensure_ascii=False, indent=2))
