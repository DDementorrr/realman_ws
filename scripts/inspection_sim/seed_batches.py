"""移动巡检的初值分批；不开启时保留原列表及顺序。"""


def seed_batches(sources, staged):
    indices = list(range(len(sources)))
    if not staged:
        return [indices]
    # 同一 TCP/场景下完全相同的输入只调用一次。
    seen = set()
    distinct = []
    for i, (seed, _) in enumerate(sources):
        key = tuple(seed)
        if key not in seen:
            seen.add(key)
            distinct.append(i)
    current = next((i for i in distinct if sources[i][1] == 'current'), None)
    # 如果第一个地图初值与当前位相同，当前位已经覆盖该尝试名额。
    first_map = next((i for i, (_, label) in enumerate(sources) if label == 'rm4d'), None)
    first = [i for i in (current, first_map) if i in distinct]
    remainder = [i for i in distinct if i not in first]
    return [batch for batch in (first, remainder) if batch]
