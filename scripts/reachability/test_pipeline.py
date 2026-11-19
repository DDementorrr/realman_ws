#!/usr/bin/env python3
"""Small integration check: signal/resume, stale/corrupt rejection and model replay."""
import json
import signal
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
import yaml

from model import ROOT, digest
from run import json_write

HERE = Path(__file__).resolve().parent


def call(out, command, *extra, config=None, expect_success=True):
    cmd = [sys.executable, str(HERE/'run.py'), '--out', str(out)]
    if config:
        cmd += ['--config', str(config)]
    result = subprocess.run(cmd + [command] + list(extra), text=True, capture_output=True, timeout=30)
    assert (result.returncode == 0) == expect_success, result.stdout + result.stderr
    return result


def main():
    parent = ROOT / 'data/reachability'
    parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='pipeline-check-', dir=parent) as tmp:
        temp = Path(tmp)
        out = temp / 'original'
        proc = subprocess.Popen([sys.executable, str(HERE/'run.py'), '--out', str(out),
                                 'sample', '--samples', '1000000'], stdout=subprocess.PIPE,
                                stderr=subprocess.PIPE, text=True)
        try:
            for line in proc.stdout:
                if '"stage":"sample"' in line:
                    proc.send_signal(signal.SIGTERM)
                    break
            stdout, stderr = proc.communicate(timeout=20)
            assert proc.returncode == 0, stdout+stderr
        finally:
            if proc.poll() is None:
                proc.kill(); proc.wait()
        completed = json.loads((out/'status.json').read_text())['completed']
        assert 0 < completed < 1000000
        previous = {p.name: digest(p) for p in out.glob('samples-*.npz')}
        budget = max(2000, completed+500)
        call(out, 'sample', '--samples', str(budget))
        assert all(digest(out/name) == value for name, value in previous.items())
        call(out, 'verify', '--full')
        call(out, 'index')
        # A changed seed cannot be silently mixed into existing shards.
        cfg = json.loads((HERE/'config/smoke.json').read_text())
        cfg['seed'] += 1
        changed = temp/'changed.json'; json_write(changed, cfg)
        result = call(out, 'sample', '--samples', str(budget), config=changed, expect_success=False)
        assert 'mismatch' in result.stderr
        # New samples invalidate previous indexes.
        call(out, 'sample', '--samples', str(budget+500))
        result = call(out, 'query', '--pose', '0', '0', '.85', '0', '0', '1', '0', expect_success=False)
        assert 'run index again' in result.stderr
        # Recompute original q with a tighter planning cap, retaining rejected q for provenance.
        cfg = json.loads((HERE/'config/smoke.json').read_text())
        limits = yaml.safe_load((ROOT/cfg['planning_limits']).read_text())
        limits['joint_limits']['joint1']['min_position'] = -1.0
        limits['joint_limits']['joint1']['max_position'] = 1.0
        limit_file = temp/'narrower.yaml'; limit_file.write_text(yaml.safe_dump(limits))
        cfg['planning_limits'] = str(limit_file.relative_to(ROOT))
        narrow_cfg = temp/'narrower.json'; json_write(narrow_cfg, cfg)
        replay_out = temp/'replayed'
        call(replay_out, 'replay', '--source', str(out), config=narrow_cfg)
        call(replay_out, 'verify', '--full', config=narrow_cfg)
        call(replay_out, 'index', config=narrow_cfg)
        with np.load(out/'samples-000000.npz') as original, np.load(replay_out/'samples-000000.npz') as replayed:
            assert np.array_equal(original['q'], replayed['q'])
            assert np.any(~replayed['within_limits'])
        call(replay_out, 'sample', config=narrow_cfg, expect_success=False)
        # Corruption is rejected before an index or query can consume the modified data.
        damaged = out/'samples-000000.npz'
        raw = damaged.read_bytes(); damaged.write_bytes(raw[:-1] + bytes([raw[-1] ^ 1]))
        call(out, 'verify', expect_success=False)
        result = call(out, 'index', expect_success=False)
        assert 'Corrupt' in result.stderr
        print(f'PASS: SIGTERM/resume preserved {completed} samples; fingerprint, stale index, '
              'corruption rejection and narrowed-limit replay passed.')


if __name__ == '__main__':
    main()
