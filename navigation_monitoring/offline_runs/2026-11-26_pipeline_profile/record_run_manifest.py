#!/usr/bin/env python3
"""Record reproducible build, input and invocation identity before replay."""
import hashlib
import json
import os
from pathlib import Path
import platform
import subprocess
import sys


def digest(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            value.update(block)
    return value.hexdigest()


def main():
    run, bag, prefix, rate, interval, max_imu, domain, age, stall = sys.argv[1:]
    root = Path(__file__).resolve().parents[3]
    package = root / 'slam/src/LIO-SAM'
    files = sorted(p for p in package.rglob('*') if p.is_file()
                   and p.suffix in ('.cpp', '.hpp', '.yaml', '.py', '.xml', '.txt')
                   and '__pycache__' not in p.parts)
    files += sorted(Path(prefix).glob('lib/*.so'))
    files += [Path(prefix) / 'lib/lio_sam/lio_sam_imuPreintegration']
    files += sorted(Path(bag).glob('*.db3'))
    files += [Path(__file__), Path(__file__).with_name('run_profile_replay.sh')]
    manifest = {
        'git_head': subprocess.check_output(
            ['git', '-C', str(root), 'rev-parse', 'HEAD'], text=True).strip(),
        'platform': platform.platform(), 'machine': platform.machine(),
        'rmw_implementation_env': os.getenv('RMW_IMPLEMENTATION', 'default'),
        'rate': float(rate), 'mapping_interval': float(interval),
        'max_imu_before_correction': int(max_imu), 'domain': int(domain),
        'imu_ready_max_age_ms': float(age), 'no_improvement_exit': stall == 'true',
        'loop_closure': False, 'save_pcd': False,
        'sha256': {str(p.resolve()): digest(p) for p in files},
    }
    with (Path(run) / 'manifest.json').open('x') as stream:
        json.dump(manifest, stream, indent=2)


if __name__ == '__main__':
    main()
