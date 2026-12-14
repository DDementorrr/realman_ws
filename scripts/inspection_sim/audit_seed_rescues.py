#!/usr/bin/env python3
"""用已有真实请求复算初值贡献；不访问任何 ROS 服务。"""
import argparse
from collections import Counter
import json
from pathlib import Path


def read_batch(path):
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    return ({(r['sample'], r['request']): r for r in rows if r['type'] == 'request'},
            [r for r in rows if r['type'] == 'sample'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('reference', type=Path)
    args = parser.parse_args()
    batches = [read_batch(args.reference/f'replay-{n}/results.jsonl') for n in (1, 2)]
    outcomes = []
    for calls, samples in batches:
        by_map = {}
        for label in ('old', 'new'):
            orders = {name: Counter() for name in ('online', 'fallback_first')}
            no_map = same_solution = 0
            for row in samples:
                sid = row['sample']
                maps = row['map_offers'][label]['requests']
                no_map += not maps
                groups = {'current': [row['common']['current']], 'zero': [row['common']['zero']],
                          'first_map': maps[:1], 'rest_map': maps[1:]}
                solutions = []
                seen_ids = set()
                for ref in groups['current'] + maps + groups['zero']:
                    if ref is None or ref in seen_ids:
                        continue
                    seen_ids.add(ref)
                    solution = calls[(sid, ref)]['solution']
                    if solution is not None:
                        if any(max(abs(a-b) for a, b in zip(solution, q)) <= .05 for q in solutions):
                            same_solution += 1
                        else:
                            solutions.append(solution)
                for name, order in [('online', ('current','first_map','rest_map','zero')),
                                    ('fallback_first', ('current','zero','first_map','rest_map'))]:
                    rescue = next((group for group in order
                                   if any(ref and calls[(sid, ref)]['qualified'] for ref in groups[group])), 'none')
                    orders[name][rescue] += 1
            by_map[label] = dict(no_map=no_map, same_solution_returns=same_solution, first_rescue=orders)
        outcomes.append(by_map)
    former, later = (batch[0] for batch in batches)
    flips = []
    for key, first in former.items():
        second = later[key]
        if first['qualified'] != second['qualified']:
            fields = ('qualified','solution','solution_joint_delta_rad','solution_joint_margin',
                      'error_code','view_rejection','reason')
            flips.append(dict(sample=key[0], request=key[1], seed=first['seed'],
                              first={k:first.get(k) for k in fields}, second={k:second.get(k) for k in fields}))
    print(json.dumps(dict(scope='existing measured requests; counterfactual order, not new IK or path evidence',
                          batches=outcomes, flips=flips), ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
