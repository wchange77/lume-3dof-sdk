#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Explicit download of pinned BROAD optical ground-truth fixtures with SHA-256 checks."""
import argparse
import hashlib
import json
from pathlib import Path
from urllib.request import urlopen


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('data_dir', type=Path)
    p.add_argument('--holdout', action='store_true', help='fetch the 8-trial holdout split')
    args = p.parse_args()
    manifest_path = Path(__file__).with_name('BROAD-holdout.json' if args.holdout else 'BROAD-manifest.json')
    manifest = json.loads(manifest_path.read_text())
    args.data_dir.mkdir(parents=True, exist_ok=True)
    for trial in manifest['trials']:
        name = trial['name']
        if Path(name).name != name or not name.endswith('.hdf5'):
            raise ValueError(f'invalid fixture name: {name}')
        dest = args.data_dir / name
        present = dest.is_file()
        if present:
            data = dest.read_bytes()
        else:
            url = f'https://raw.githubusercontent.com/dlaidig/broad/{manifest["revision"]}/data_hdf5/{name}'
            with urlopen(url, timeout=30) as reply:
                data = reply.read(16_000_001)
            if len(data) > 16_000_000:
                raise ValueError(f'fixture too large: {name}')
        if hashlib.sha256(data).hexdigest() != trial['sha256']:
            raise ValueError(f'fixture checksum mismatch (not overwritten): {name}')
        if not present:
            with dest.open('xb') as f:
                f.write(data)
        print(f'OK {name}', flush=True)
    saved = args.data_dir / 'BROAD-manifest.json'
    if saved.exists():
        if json.loads(saved.read_text()) != manifest:
            raise ValueError(f'dataset manifest differs (not overwritten): {saved}')
    else:
        with saved.open('xb') as f:
            f.write(manifest_path.read_bytes())


if __name__ == '__main__':
    main()
