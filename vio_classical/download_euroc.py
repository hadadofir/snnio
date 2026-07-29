"""
Download EuRoC MAV dataset sequences for VIO benchmarking.

EuRoC is the standard VIO benchmark: stereo camera (752x480, 20 Hz) + IMU (200 Hz)
recorded on a Micro Aerial Vehicle in indoor environments.

As of 2026, ASL's old per-sequence direct-download host
(robotics.ethz.ch/~asl-datasets) is retired. The dataset now lives on the ETH
Research Collection as three multi-sequence bundles (machine_hall.zip,
vicon_room1.zip, vicon_room2.zip), each containing every sequence in that
group as a nested per-sequence .zip (same layout as the old files). The first
sequence requested from a bundle downloads the whole bundle into
<out>/_bundles/ and caches it there; later sequences from the same bundle
reuse that cached copy instead of re-downloading.

Available sequences:
  Machine Hall:   MH_01_easy  MH_02_easy  MH_03_medium  MH_04_difficult  MH_05_difficult
  Vicon Room:     V1_01_easy  V1_02_medium  V1_03_difficult
                  V2_01_easy  V2_02_medium  V2_03_difficult

For VIO front-end benchmarking, MH_01_easy is the standard starting point.

Usage:
    python download_euroc.py                   # downloads MH_01_easy (~1.8 GB, plus one-time ~12.7 GB machine_hall.zip bundle fetch)
    python download_euroc.py --seq V1_01_easy
    python download_euroc.py --list            # show all available sequences
"""

import argparse
import shutil
import urllib.request
import zipfile
from pathlib import Path

# ETH Research Collection bitstream URLs (DOI 10.3929/ethz-b-000690084).
# Each bundle contains every sequence in its group, nested as
# "<bundle>/<seq_name>/<seq_name>.zip" (plus a .bag of the same sequence).
BUNDLE_URLS = {
    'machine_hall': 'https://www.research-collection.ethz.ch/server/api/core/bitstreams/7b2419c1-62b5-4714-b7f8-485e5fe3e5fe/content',
    'vicon_room1':  'https://www.research-collection.ethz.ch/server/api/core/bitstreams/02ecda9a-298f-498b-970c-b7c44334d880/content',
    'vicon_room2':  'https://www.research-collection.ethz.ch/server/api/core/bitstreams/ea12bc01-3677-4b4c-853d-87c7870b8c44/content',
}

# Approximate bundle sizes in MB (decimal), for the progress message.
BUNDLE_SIZES_MB = {
    'machine_hall': 12684,
    'vicon_room1':  6042,
    'vicon_room2':  6013,
}

SEQUENCE_BUNDLE = {
    'MH_01_easy':       'machine_hall',
    'MH_02_easy':       'machine_hall',
    'MH_03_medium':     'machine_hall',
    'MH_04_difficult':  'machine_hall',
    'MH_05_difficult':  'machine_hall',
    'V1_01_easy':       'vicon_room1',
    'V1_02_medium':     'vicon_room1',
    'V1_03_difficult':  'vicon_room1',
    'V2_01_easy':       'vicon_room2',
    'V2_02_medium':     'vicon_room2',
    'V2_03_difficult':  'vicon_room2',
}


def progress_hook(block_num, block_size, total_size):
    downloaded = block_num * block_size
    pct = min(100, downloaded * 100 / total_size) if total_size > 0 else 0
    mb  = downloaded / 1e6
    print(f"\r  {pct:5.1f}%  {mb:.0f} MB", end='', flush=True)


def download_bundle(bundle_name: str, cache_dir: Path) -> Path:
    bundle_path = cache_dir / f'{bundle_name}.zip'
    if bundle_path.exists():
        print(f"  Bundle already downloaded: {bundle_path}")
        return bundle_path

    cache_dir.mkdir(parents=True, exist_ok=True)
    url = BUNDLE_URLS[bundle_name]
    size_mb = BUNDLE_SIZES_MB.get(bundle_name, '?')
    print(f"Downloading {bundle_name}.zip bundle (~{size_mb} MB, holds every "
          f"sequence in this group; cached for reuse)...")
    try:
        urllib.request.urlretrieve(url, bundle_path, reporthook=progress_hook)
    except BaseException:
        # Don't leave a truncated bundle behind that a later run mistakes
        # for a complete, cached download.
        bundle_path.unlink(missing_ok=True)
        raise
    print()
    return bundle_path


def download_sequence(seq_name: str, out_dir: Path) -> Path:
    if seq_name not in SEQUENCE_BUNDLE:
        raise ValueError(f"Unknown sequence '{seq_name}'. Use --list to see options.")

    seq_path = out_dir / seq_name
    if seq_path.exists():
        print(f"  Already exists: {seq_path}")
        return seq_path

    bundle_name = SEQUENCE_BUNDLE[seq_name]
    bundle_path = download_bundle(bundle_name, out_dir / '_bundles')

    inner_member = f'{bundle_name}/{seq_name}/{seq_name}.zip'
    out_dir.mkdir(parents=True, exist_ok=True)
    inner_zip_path = out_dir / f'{seq_name}.zip'

    print(f"Extracting {inner_member} from {bundle_path.name}...")
    with zipfile.ZipFile(bundle_path, 'r') as bundle_zf:
        with bundle_zf.open(inner_member) as src, open(inner_zip_path, 'wb') as dst:
            shutil.copyfileobj(src, dst)

    print(f"Extracting to {seq_path}...")
    with zipfile.ZipFile(inner_zip_path, 'r') as zf:
        zf.extractall(seq_path)

    inner_zip_path.unlink()
    print(f"Done: {seq_path}")
    return seq_path


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--seq',  default='MH_01_easy', choices=list(SEQUENCE_BUNDLE))
    parser.add_argument('--out',  default='../data/euroc')
    parser.add_argument('--list', action='store_true')
    args = parser.parse_args()

    if args.list:
        print("Available EuRoC sequences (grouped by bundle; the first "
              "sequence requested from a bundle downloads and caches the "
              "whole bundle, ~6-12.7 GB, for the others):")
        for bundle_name, size_mb in BUNDLE_SIZES_MB.items():
            seqs = [s for s, b in SEQUENCE_BUNDLE.items() if b == bundle_name]
            print(f"  {bundle_name} (~{size_mb} MB): {', '.join(sorted(seqs))}")
    else:
        seq_path = download_sequence(args.seq, Path(args.out))
        print(f"\nRun the front-end on this sequence:")
        print(f"  python feature_tracker.py --euroc {seq_path}")
