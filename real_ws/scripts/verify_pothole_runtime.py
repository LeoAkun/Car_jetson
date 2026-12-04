#!/usr/bin/env python3
"""Verify that ROS imports and launches the canonical pothole detector."""

from __future__ import annotations

import hashlib
import importlib.util
from pathlib import Path
import subprocess
import sys


SCRIPT_PATH = Path(__file__).resolve()
REAL_WS_ROOT = SCRIPT_PATH.parents[1]
SOURCE_ROOT = REAL_WS_ROOT / 'src' / 'perception' / 'ground'
EXPECTED_PREFIX = (REAL_WS_ROOT / 'install' / 'ground').resolve()
VALIDATED_HASHES = {
    'ground/height_map_pothole_detector.py': (
        'cf84bd2efdb0a51fa5423f39156bb13a50410aacdad0968a987fd4baee998f71'
    ),
    'ground/dropoff_detector.py': (
        '9e1d06e16c2bf19b2c08be7f13443ad0b0b4c036189862e7f0a3c21fc4c7834d'
    ),
}


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    return digest.hexdigest()


def command_output(arguments: list[str]) -> str:
    result = subprocess.run(
        arguments,
        check=True,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    return result.stdout.strip()


def imported_module_path(module_name: str) -> Path:
    specification = importlib.util.find_spec(module_name)
    if specification is None or specification.origin is None:
        raise RuntimeError(f'cannot import {module_name!r}')
    return Path(specification.origin).resolve()


def main() -> int:
    errors: list[str] = []

    try:
        active_prefix = Path(command_output(
            ['ros2', 'pkg', 'prefix', 'ground'])).resolve()
    except (FileNotFoundError, subprocess.CalledProcessError) as error:
        print(f"[ERROR] cannot resolve ROS package 'ground': {error}")
        return 1

    if active_prefix != EXPECTED_PREFIX:
        errors.append(
            'active ground package is not this checkout: '
            f'expected {EXPECTED_PREFIX}, got {active_prefix}'
        )
    else:
        print(f'[OK] active package prefix: {active_prefix}')

    modules = {
        'ground.height_map_pothole_detector': (
            SOURCE_ROOT / 'ground' / 'height_map_pothole_detector.py'),
        'ground.dropoff_detector': (
            SOURCE_ROOT / 'ground' / 'dropoff_detector.py'),
    }
    for module_name, source in modules.items():
        try:
            imported = imported_module_path(module_name)
        except RuntimeError as error:
            errors.append(str(error))
            continue
        source = source.resolve()
        if imported != source:
            errors.append(
                f'imported module is not this checkout: '
                f'{module_name} -> {imported}, expected {source}'
            )
        elif sha256(imported) != sha256(source):
            errors.append(
                f'imported module is stale or from another workspace: '
                f'{imported} != {source}'
            )
        else:
            print(f'[OK] imported module matches source: {module_name} -> {imported}')

    shared_files = (
        'config/pothole_detector.yaml',
        'config/pothole_detector_indoor.yaml',
        'launch/pothole_detector.launch.py',
    )
    for relative_path in shared_files:
        source = SOURCE_ROOT / relative_path
        installed = active_prefix / 'share' / 'ground' / relative_path
        try:
            source_hash = sha256(source)
            installed_hash = sha256(installed)
        except OSError as error:
            errors.append(str(error))
            continue
        if source_hash != installed_hash:
            errors.append(
                f'installed file is stale: {installed} '
                f'({installed_hash}) != {source} ({source_hash})'
            )
        else:
            print(f'[OK] installed file matches source: {relative_path}')

    for relative_path, validated_hash in VALIDATED_HASHES.items():
        current_hash = sha256(SOURCE_ROOT / relative_path)
        if current_hash == validated_hash:
            print(f'[OK] field-validated core hash: {relative_path} {current_hash}')
        else:
            print(
                f'[WARN] {relative_path} differs from the 2026-11-17 '
                f'field baseline: {current_hash} != {validated_hash}'
            )

    try:
        executables = command_output(['ros2', 'pkg', 'executables', 'ground'])
    except (FileNotFoundError, subprocess.CalledProcessError) as error:
        errors.append(f'cannot list ground executables: {error}')
    else:
        expected_executable = 'ground height_map_pothole_detector'
        if expected_executable not in executables.splitlines():
            errors.append(f'missing ROS executable: {expected_executable}')
        else:
            print(f'[OK] ROS executable: {expected_executable}')

    if errors:
        for error in errors:
            print(f'[ERROR] {error}')
        return 1

    print('[OK] pothole runtime is canonical and up to date')
    return 0


if __name__ == '__main__':
    sys.exit(main())
