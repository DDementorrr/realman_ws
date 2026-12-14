#!/usr/bin/env python3
"""生成并检查四组可重复多目标域场景，不启动仿真。"""
import argparse
import json
from pathlib import Path
import subprocess
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
CASES = (
    dict(name='domains2-seed3101', domains=2, domain_seed=2026120301, seed=2026120311),
    dict(name='domains2-seed3102', domains=2, domain_seed=2026120302, seed=2026120312),
    dict(name='domains3-seed3103', domains=3, domain_seed=2026120303, seed=2026120313),
    dict(name='domains3-seed3104', domains=3, domain_seed=2026120304, seed=2026120314),
)


def validate_case(case_dir):
    scene_dir = case_dir / 'scene'
    truth = json.loads((scene_dir / 'truth_scoring_only.json').read_text())
    collision = json.loads((scene_dir / 'collision_map.json').read_text())
    sdf_root = ET.parse(scene_dir / 'scene.sdf').getroot()
    world = sdf_root.find('world')
    models = {model.attrib['name']: model for model in world.findall('model')}
    errors = []
    ids = [item['id'] for item in truth['markers']]
    if len(ids) != len(set(ids)):
        errors.append('duplicate_marker_ids')
    sdf_marker_ids = {int(name.removeprefix('marker_')) for name in models
                      if name.startswith('marker_') and name.removeprefix('marker_').isdigit()}
    if sdf_marker_ids != set(ids):
        errors.append('sdf_marker_id_set_mismatch')
    if any(not (scene_dir/f'id{marker_id}.png').is_file() for marker_id in ids):
        errors.append('marker_texture_missing')
    domain_summaries = []
    centers = []
    for domain in truth['domains']:
        center = domain['center_world_xy_m']
        centers.append(center)
        if any(abs(value) > 2.0 for value in center):
            errors.append(f"domain_{domain['domain_id']}_outside_4m_square")
        markers = [item for item in truth['markers'] if item['domain_id'] == domain['domain_id']]
        xy = [item['center_world_m'][:2] for item in markers]
        z = [item['center_world_m'][2] for item in markers]
        x_span = max(value[0] for value in xy) - min(value[0] for value in xy)
        y_span = max(value[1] for value in xy) - min(value[1] for value in xy)
        z_span = max(z) - min(z)
        domain_summaries.append(dict(domain_id=domain['domain_id'], target_count=len(markers),
            center_world_xy_m=center, marker_ids=sorted(item['id'] for item in markers),
            world_xy_bounds_m=[[min(p[i] for p in xy), max(p[i] for p in xy)] for i in (0, 1)],
            world_xy_span_m=[x_span, y_span], height_bounds_world_m=[min(z), max(z)],
            height_span_m=z_span))
        if len(markers) not in (4, 5) or x_span > .600001 or y_span > .600001 or z_span > .200001:
            errors.append(f"domain_{domain['domain_id']}_target_bounds_invalid")
        wall_name = f"inspection_wall_{domain['domain_id']}"
        model = models.get(wall_name)
        if model is None:
            errors.append(f'missing_sdf_{wall_name}')
    minimum_center_distance = min(
        ((sum((a[i] - b[i]) ** 2 for i in (0, 1)) ** .5)
         for i, a in enumerate(centers) for b in centers[i+1:]), default=float('inf'))
    if minimum_center_distance < 1.25:
        errors.append('target_domains_too_close')

    sdf_boxes = {}
    for name, model in models.items():
        collision_geom = model.find('link/collision/geometry/box/size')
        if collision_geom is None:
            continue
        pose = [float(part) for part in model.findtext('pose').split()]
        size = [float(part) for part in collision_geom.text.split()]
        sdf_boxes[name] = dict(name=name, center=pose[:3], size=size, yaw=pose[5])
    collision_boxes = {box['name']: box for box in collision['boxes']}
    if set(sdf_boxes) != set(collision_boxes):
        errors.append('sdf_collision_map_model_set_mismatch')
    for name in set(sdf_boxes) & set(collision_boxes):
        actual, expected = sdf_boxes[name], collision_boxes[name]
        if any(abs(a-b) > 1e-9 for a, b in zip(actual['center'], expected['center'])) or \
                any(abs(a-b) > 1e-9 for a, b in zip(actual['size'], expected['size'])) or \
                abs(actual['yaw']-expected['yaw']) > 1e-9:
            errors.append(f'sdf_collision_map_geometry_mismatch_{name}')
    return dict(case=case_dir.name, seeds=dict(point=truth['seed'], domain=truth['domain_seed']),
                domain_count=len(truth['domains']), minimum_center_distance_m=minimum_center_distance,
                domains=domain_summaries, sdf_collision_map_consistent=not any(
                    'sdf_collision_map' in error for error in errors), errors=errors)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path,
                        help='必须是尚不存在的新records目录')
    args = parser.parse_args()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    summaries = []
    for case in CASES:
        case_dir = output / case['name']
        scene_dir = case_dir / 'scene'
        case_dir.mkdir(parents=True, exist_ok=True)
        command = [sys.executable, str(ROOT/'scripts/inspection_sim/generate_scene.py'),
                   '--output', str(scene_dir), '--domains', str(case['domains']),
                   '--seed', str(case['seed']), '--domain-seed', str(case['domain_seed'])]
        result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
        (case_dir/'generate.log').write_text(result.stdout + result.stderr)
        (case_dir/'generate_exit_code').write_text(f'{result.returncode}\n')
        if result.returncode:
            raise SystemExit(f"generator failed for {case['name']}; see {case_dir/'generate.log'}")
        summary = validate_case(case_dir)
        summaries.append(summary)
        if summary['errors']:
            raise SystemExit(f"validation failed for {case['name']}: {summary['errors']}")
    report = dict(schema_version=1, generated_by='scripts/inspection_sim/prepare_multidomain_scenes.py',
                  target_domains_are_not_planned_base_stations=True, cases=summaries)
    (output/'scene_validation.json').write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
