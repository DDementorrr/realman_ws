"""成功的巡检仿真只长期保存用于复核的原始深度帧。"""
from collections import defaultdict
import filecmp
import json
import os


def add_depth_recording_argument(parser):
    modes = ('keyframes', 'all')
    mode = os.environ.get('INSPECTION_DEPTH_RECORDING', 'keyframes')
    if mode not in modes:
        parser.error('INSPECTION_DEPTH_RECORDING must be keyframes or all')
    parser.add_argument('--depth-recording', choices=modes, default=mode,
                        help='成功任务保留原始深度关键帧（默认）或保留全部已采集深度')


def finish_depth_recording(output, mode, successful):
    """只整理本次输出。失败或中断留下采集时已有的原始证据。"""
    result = dict(mode=mode, selection='all', files_before=0, files_removed=0,
                  bytes_before=0, bytes_removed=0)
    compact = successful and mode == 'keyframes'
    if compact:
        result['selection'] = 'keyframes'

    for folder in sorted(output.rglob('raw_depth')):
        if not folder.is_dir():
            continue
        records = {}
        for depth_path in sorted(folder.glob('*.npy')):
            frame_path = folder.parent / f'{depth_path.stem}.json'
            size = depth_path.stat().st_size
            result['files_before'] += 1
            result['bytes_before'] += size
            if compact and frame_path.is_file():
                metadata = json.loads(frame_path.read_text())
                if metadata.get('files', {}).get('depth_raw') == f'raw_depth/{depth_path.name}':
                    records[depth_path.stem] = (depth_path, frame_path, metadata, size)

        retained = {stem for stem in records if '_rejected' in stem
                    or stem.startswith('origin_recovery_') or '_alternate_probe_' in stem}
        for stem in tuple(retained):
            target = stem.split('_', 1)[0]
            if target.startswith('id') and target[2:].isdigit():
                retained.update((f'{target}_photo', f'{target}_remeasure'))
        for stem in ('origin_pnp_best_group', 'home_start'):
            if stem in records:
                retained.add(stem)
                break

        photos_by_planner = defaultdict(list)
        for stem, (_, _, metadata, _) in records.items():
            if not stem.endswith('_photo'):
                continue
            if not metadata.get('observation'):
                retained.add(stem)
                continue
            # 规划器对照的照片以 <planner>_id_ 开头，各保留一个正常实例。
            planner, _, _ = stem.rpartition('_id_')
            photos_by_planner[planner].append(stem)
        for photos in photos_by_planner.values():
            first = min(photos, key=lambda stem: records[stem][2]['stamp_s'])
            retained.update((first, first.removesuffix('_photo') + '_remeasure'))

        saved_by_stamp = {}
        for stem, (depth_path, frame_path, metadata, size) in records.items():
            if stem in retained:
                stamp = metadata.get('depth_stamp_s')
                existing = saved_by_stamp.get(stamp)
                if stamp is None or existing is None or not filecmp.cmp(depth_path, existing, shallow=False):
                    if stamp is not None:
                        saved_by_stamp[stamp] = depth_path
                    continue
                metadata['files']['depth_raw'] = f'raw_depth/{existing.name}'
            else:
                del metadata['files']['depth_raw']
            # 先更新索引。即使在两步之间中断，也不会留下指向已删文件的记录。
            pending = frame_path.with_suffix('.json.tmp')
            pending.write_text(json.dumps(metadata, indent=2) + '\n')
            pending.replace(frame_path)
            depth_path.unlink()
            result['files_removed'] += 1
            result['bytes_removed'] += size

    result['files_after'] = result['files_before'] - result['files_removed']
    result['bytes_after'] = result['bytes_before'] - result['bytes_removed']
    (output/'depth_recording.json').write_text(json.dumps(result, indent=2) + '\n')
    return result
