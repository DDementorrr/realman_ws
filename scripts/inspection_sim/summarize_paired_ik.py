#!/usr/bin/env python3
"""把两批相同输入 IK 的真实调用与各策略对同一结果的引用分开。"""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
from statistics import median

from summarize_multistation_ik import code_bucket


def metrics(rows):
    real = [row for row in rows if row.get('sent')]
    success = [row for row in real if row['ik_success']]
    failure = [row for row in real if not row['ik_success']]
    results = dict(references=len(rows), sent_references=len(real), ik_successes=len(success), failures=len(failure),
                   qualified=sum(row['qualified'] for row in rows),
                   code_counts=dict(Counter(code_bucket(row) for row in rows)))
    for label, group in (('success', success), ('failure', failure)):
        times = [row['duration_ms'] for row in group]
        results[label + '_wait_ms'] = sum(times)
        results[label + '_mean_ms'] = sum(times)/len(times) if times else None
        results[label + '_p50_ms'] = median(times) if times else None
    for name in ('seed_fk_position_m', 'seed_fk_orientation_rad', 'seed_distance_from_current_rad'):
        icol = [row[name] for row in rows]
        results[name + '_p50'] = median(icol) if icol else None
        results[name + '_p95'] = sorted(icol)[math.ceil(.95*len(icol))-1] if icol else None
    return results


def usable(row):
    return row is not None and not row.get('transport_status')


def batch(path, selected):
    lines = [json.loads(line) for line in (path/'results.jsonl').read_text().splitlines()]
    requests = {(row['sample'], row['request']): row for row in lines if row['type'] == 'request'}
    samples = [row for row in lines if row['type'] == 'sample']
    if len(samples) != selected['sample_count']:
        raise ValueError('incomplete replay batch')
    outcomes = Counter()
    first_rows = {label: [] for label in ('current', 'old', 'new')}
    offers = {label: Counter() for label in ('old', 'new')}
    sample_results = []
    for sample in samples:
        sid = sample['sample']

        def resolve(ref):
            return requests.get((sid, ref))

        def qualifies(ref):
            return bool(ref and resolve(ref)['qualified'])

        current = sample['common']['current']
        zero = sample['common']['zero']
        if current:
            first_rows['current'].append(resolve(current))
        equal = {}
        for name, offer in sample['map_offers'].items():
            all_map = offer['requests']
            first = all_map[0] if all_map else None
            equal[name] = resolve(first)
            if first:
                first_rows[name].append(resolve(first))
            full = [ref for ref in [current, *all_map, zero] if ref]
            without_map = qualifies(current) or qualifies(zero)
            first_qualifies = qualifies(first)
            any_map = any(map(qualifies, all_map))
            num_unique = len(set(full))
            offers[name].update(dict(
                samples=1, map_hits=int(offer['hit']), raw_map_picked=offer['picked'],
                map_slots=len(all_map), map_slot_sent=sum(resolve(ref).get('sent', False) for ref in all_map),
                map_unique_inputs=len(set(all_map)), map_duplicate_slots=len(all_map)-len(set(all_map)),
                missing_map=int(not all_map), full_slots=len(full), full_unique_inputs=num_unique,
                full_duplicate_slots=len(full)-num_unique,
                first_map_qualified=int(first_qualifies), all_map_qualified=int(any_map),
                first_to_all_map_rescues=int(any_map and not first_qualifies),
                fallback_only_qualified=int(without_map), default_full_qualified=int(without_map or any_map),
                default_full_rescues_over_fallback=int(any_map and not without_map),
                default_full_rescues_over_fallback_and_first=int(any_map and not (without_map or first_qualifies))))
        old, new = equal['old'], equal['new']
        if old is None or new is None:
            outcome = 'both_missing' if old is new is None else 'old_missing' if old is None else 'new_missing'
        elif not usable(old) or not usable(new):
            outcome = 'incomplete_transport'
        else:
            outcome = {(True, True): 'both_qualified', (True, False): 'only_old',
                       (False, True): 'only_new', (False, False): 'both_unqualified'}[
                           bool(old['qualified']), bool(new['qualified'])]
        outcomes[outcome] += 1
        sample_results.append(dict(sample=sid, outcome=outcome, current_qualified=qualifies(current),
                                   old_first=old['request'] if old else None, new_first=new['request'] if new else None))
    equal_refs = {label: metrics(rows) for label, rows in first_rows.items()}
    slot_refs = sum(offer['full_slots'] for offer in offers.values())
    return dict(pair_outcomes=dict(outcomes), equal_budget=equal_refs, default_budget=offers,
                physical_calls=metrics(list(requests.values())),
                slot_reuses_within_and_across_strategies=slot_refs-len(requests),
                sample_results=sample_results), requests


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('samples', type=Path)
    parser.add_argument('batch1', type=Path)
    parser.add_argument('batch2', type=Path)
    args = parser.parse_args()
    selected = json.loads(args.samples.read_text())
    first, requests1 = batch(args.batch1, selected)
    second, requests2 = batch(args.batch2, selected)
    if requests1.keys() != requests2.keys():
        raise ValueError('batch request identity differs')
    flips = []
    code_changes = []
    for key, previous in requests1.items():
        current = requests2[key]
        if current['qualified'] != previous['qualified']:
            flips.append(dict(sample=key[0], request=key[1], batch1=previous['qualified'], batch2=current['qualified']))
        if current['error_code'] != previous['error_code']:
            code_changes.append(dict(sample=key[0], request=key[1], batch1=previous['error_code'], batch2=current['error_code']))
    print(json.dumps(dict(samples=selected['sample_count'], batch1=first, batch2=second,
                          request_qualification_flips=flips, request_error_code_changes=code_changes), indent=2))


if __name__ == '__main__':
    main()
