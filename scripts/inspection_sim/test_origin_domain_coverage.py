#!/usr/bin/env python3
"""原点扫描漏掉域内一个标识时，评分必须失败。"""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


class OriginDomainCoverageTest(unittest.TestCase):
    def test_partial_domain_fails_and_reports_missing_id(self):
        with tempfile.TemporaryDirectory() as tmp:
            case = Path(tmp)
            scan = case/'scan'
            (scan/'run').mkdir(parents=True)
            (case/'scene').mkdir()
            (case/'scene/truth_scoring_only.json').write_text(json.dumps(
                {'domains': [{'domain_id': 1, 'marker_ids': [1, 2]}]}))
            (scan/'exit_code').write_text('0\n')
            (scan/'run/origin_scan_summary.json').write_text(json.dumps(
                {'observed_ids': [1], 'initial_base_position_m': [0, 0, 0]}))
            result = subprocess.run([sys.executable, str(Path(__file__).with_name(
                'score_origin_domain_coverage.py')), str(case)], check=False, capture_output=True, text=True)
            self.assertEqual(result.returncode, 2, result.stderr)
            report = json.loads((scan/'scan_domain_coverage.json').read_text())
            self.assertFalse(report['every_domain_observed_at_origin'])
            self.assertEqual(report['domains'][0]['missing_ids'], [2])


if __name__ == '__main__':
    unittest.main()
