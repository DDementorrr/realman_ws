#!/usr/bin/env python3
"""用独立真值事后汇总原点视觉扫描对各目标域的覆盖。"""
import json
from pathlib import Path
import sys


def main():
    if len(sys.argv) not in (2, 3):
        raise SystemExit('Usage: score_origin_domain_coverage.py CASE_DIR [SCAN_DIR]')
    case_dir = Path(sys.argv[1])
    truth = json.loads((case_dir/'scene/truth_scoring_only.json').read_text())
    scan_dir = Path(sys.argv[2]) if len(sys.argv) == 3 else case_dir/'scan'
    exit_code = int((scan_dir/'exit_code').read_text().strip())
    if exit_code != 0:
        raise SystemExit(f'origin scan did not exit successfully: {exit_code}')
    summary = json.loads((scan_dir/'run/origin_scan_summary.json').read_text())
    observed = set(summary['observed_ids'])
    domains = truth.get('domains', [])
    result = []
    for domain in domains:
        expected = set(domain['marker_ids'])
        visible = sorted(expected & observed)
        missing = sorted(expected - observed)
        result.append(dict(domain_id=domain['domain_id'], target_count=len(expected),
                           observed_ids=visible, observed_count=len(visible),
                           missing_ids=missing, observed_at_origin=bool(expected) and not missing))
    success = bool(domains) and all(domain['observed_at_origin'] for domain in result)
    report = dict(case=case_dir.name, scan_directory=str(scan_dir), scan_exit_code=exit_code,
                  initial_base_position_m=summary['initial_base_position_m'],
                  pnp_observed_ids=sorted(observed), domains=result,
                  every_domain_observed_at_origin=success,
                  evidence='run/origin_scan_summary.json from the D455/PnP scan; truth used only after scan')
    path = scan_dir/'scan_domain_coverage.json'
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(report, ensure_ascii=False, indent=2))
    return 0 if success else 2


if __name__ == '__main__':
    raise SystemExit(main())
