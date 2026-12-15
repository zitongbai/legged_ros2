#!/usr/bin/env python3
"""Fetch only the pinned Unitree MJCF assets, or verify an offline mesh cache."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
from pathlib import Path
import subprocess
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[2]
SOURCES = {
    'g1': 'unitree_ros/42af0795621533717003885bdcbe1c88266a1ce4/robots/g1_description',
    'go2': 'unitree_mujoco/1a37b051a10be723405b7ed6dc839361af036d88/unitree_robots/go2',
}


def matches(path, digest):
    return path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest() == digest


def prepare(robot, cache):
    directory = ROOT / f'robots/{robot}_description/mjcf'
    paths = [ROOT / f'third_party/unitree_mujoco/unitree_robots/{robot}']
    if cache:
        paths.insert(0, cache / robot)

    def install(line):
        digest, name = line.split()
        target = directory / name
        if matches(target, digest):
            return
        if target.exists():
            raise ValueError(f'Unexpected local mesh, refusing to overwrite {target}')
        with TemporaryDirectory(dir=directory) as tmp:
            candidate = Path(tmp) / target.name
            for path in paths:
                if matches(path / name, digest):
                    candidate.write_bytes((path / name).read_bytes())
                    break
            else:
                if cache:
                    raise FileNotFoundError(f'Missing or invalid {cache / robot / name}')
                url = f'https://raw.githubusercontent.com/unitreerobotics/{SOURCES[robot]}/{name}'
                subprocess.run(
                    ['curl', '-fsSL', '--retry', '3', url, '-o', candidate], check=True
                )
            if not matches(candidate, digest):
                raise ValueError(f'Checksum mismatch for {name}')
            target.parent.mkdir(exist_ok=True)
            candidate.replace(target)

    manifest = (directory / 'meshes.sha256').read_text().splitlines()
    with ThreadPoolExecutor(max_workers=4) as pool:
        list(pool.map(install, manifest))
    print(f'{robot}: verified {len(manifest)} meshes')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        '--offline', type=Path, help='Directory containing g1/meshes and go2/assets'
    )
    args = parser.parse_args()
    for model in SOURCES:
        prepare(model, args.offline)
