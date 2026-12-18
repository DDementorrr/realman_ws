"""冻结候选池的流式读取、完整性摘要和策略候选筛选。"""
import gzip
import hashlib
import json
from collections import Counter

from inspection_core.candidate_ranking import candidate_sort_key


def pool_open(path):
    """按文件后缀打开普通或 gzip 压缩的 UTF-8 候选记录。"""
    opener = gzip.open if str(path).endswith('.gz') else open
    return opener(path, 'rt', encoding='utf-8')


def file_sha256(path):
    """分块计算大型记录文件的 SHA256，避免一次读入内存。"""
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def pool_header(path):
    """读取冻结池首个大数组之前的元数据，兼容未压缩记录。"""
    with pool_open(path) as stream:
        header = []
        for line in stream:
            if line.lstrip().startswith('"generation_events"'):
                return json.loads(''.join(header).rstrip().rstrip(',') + '}')
            header.append(line)
    raise ValueError('冻结池缺少 generation_events')


def iter_json_array(path, key):
    """逐对象读取 JSON 数组，避免把大型冻结池整体载入内存。"""
    decoder = json.JSONDecoder()
    with pool_open(path) as stream:
        prefix = f'"{key}": ['
        for line in stream:
            if prefix in line:
                buffer = line.split('[', 1)[1]
                break
        else:
            raise ValueError(f'JSON 中未找到数组：{key}')

        offset = 0
        while True:
            while offset < len(buffer) and buffer[offset] in ' \t\n\r,':
                offset += 1
            if offset < len(buffer) and buffer[offset] == ']':
                return
            if offset == len(buffer):
                buffer = stream.read(1024 * 1024)
                offset = 0
                if not buffer:
                    raise ValueError(f'JSON 数组未闭合：{key}')
                continue
            try:
                value, end = decoder.raw_decode(buffer, offset)
            except json.JSONDecodeError:
                chunk = stream.read(1024 * 1024)
                if not chunk:
                    raise
                buffer = buffer[offset:] + chunk
                offset = 0
                continue
            yield value
            offset = end


def select_fixed_pool_candidates(pool_path, station, top_k, target_id=None):
    """从一个冻结池为排序/Seed 消融选择固定 K 个候选。"""
    strategies = {
        'G': None, 'B-old': 'old_map', 'B-new': 'new_map',
        'S-old': None, 'S-new': None,
        'BS-old': 'old_map', 'BS-new': 'new_map',
    }
    selected = {name: {} for name in strategies}
    counts = Counter()
    seen = set()
    for candidate in iter_json_array(pool_path, 'candidates'):
        if candidate.get('stage') != 'station_view' or int(candidate['station']) != station:
            continue
        if target_id is not None and int(candidate['marker_id']) != target_id:
            continue
        if str(candidate.get('candidate_status', '')).startswith('rejected:'):
            continue
        candidate_id = candidate['candidate_id']
        if candidate_id in seen:
            continue
        seen.add(candidate_id)
        group = (int(candidate['marker_id']), int(candidate['degradation_stage']))
        counts[group] += 1
        for strategy, map_name in strategies.items():
            rows = selected[strategy].setdefault(group, [])
            rows.append(candidate)
            # S 策略只改变 Seed，候选顺序和 G 完全一致。
            order_map = None if strategy in ('S-old', 'S-new') else map_name
            rows.sort(key=lambda row: candidate_sort_key(row, order_map))
            del rows[top_k:]
    return selected, dict(candidate_count=sum(counts.values()),
                          candidate_groups={f'{marker}:{stage}': count
                                            for (marker, stage), count in sorted(counts.items())})
