"""按确定顺序将关节初值划分为分阶段 IK 批次。"""


def seed_batches(sources, staged):
    """返回初值索引批次；关闭分阶段搜索时保持输入列表原顺序。"""
    indices = list(range(len(sources)))
    if not staged:
        return [indices]

    # 同一场景下完全相同的关节初值只求解一次，保留首次出现的标签。
    seen = set()
    distinct = []
    for index, (seed, _) in enumerate(sources):
        key = tuple(seed)
        if key not in seen:
            seen.add(key)
            distinct.append(index)

    current = next((index for index in distinct
                    if sources[index][1] == 'current'), None)
    first_map = next((index for index, (_, label) in enumerate(sources)
                      if label == 'rm4d'), None)
    first = [index for index in (current, first_map) if index in distinct]
    remainder = [index for index in distinct if index not in first]
    return [batch for batch in (first, remainder) if batch]
