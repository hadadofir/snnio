"""
Download EuRoC MAV dataset sequences for VIO benchmarking.

EuRoC is the standard VIO benchmark: stereo camera (752x480, 20 Hz) + IMU (200 Hz)
recorded on a Micro Aerial Vehicle in indoor environments.

Available sequences:
  Machine Hall:   MH_01_easy  MH_02_easy  MH_03_medium  MH_04_difficult  MH_05_difficult
  Vicon Room:     V1_01_easy  V1_02_medium  V1_03_difficult
                  V2_01_easy  V2_02_medium  V2_03_difficult

For VIO front-end benchmarking, MH_01_easy is the standard starting point.

Usage:
    python download_euroc.py                   # downloads MH_01_easy (~2 GB)
    python download_euroc.py --seq V1_01_easy
    python download_euroc.py --list            # show all available sequences
"""

import argparse
import os
import urllib.request
import zipfile
from pathlib import Path

# Official ASL/ETH Zurich EuRoC download URLs
SEQUENCES = {
    'MH_01_easy':       'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/machine_hall/MH_01_easy/MH_01_easy.zip',
    'MH_02_easy':       'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/machine_hall/MH_02_easy/MH_02_easy.zip',
    'MH_03_medium':     'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/machine_hall/MH_03_medium/MH_03_medium.zip',
    'MH_04_difficult':  'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/machine_hall/MH_04_difficult/MH_04_difficult.zip',
    'MH_05_difficult':  'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/machine_hall/MH_05_difficult/MH_05_difficult.zip',
    'V1_01_easy':       'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/vicon_room1/V1_01_easy/V1_01_easy.zip',
    'V1_02_medium':     'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/vicon_room1/V1_02_medium/V1_02_medium.zip',
    'V1_03_difficult':  'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/vicon_room1/V1_03_difficult/V1_03_difficult.zip',
    'V2_01_easy':       'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/vicon_room2/V2_01_easy/V2_01_easy.zip',
    'V2_02_medium':     'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/vicon_room2/V2_02_medium/V2_02_medium.zip',
    'V2_03_difficult':  'http://robotics.ethz.ch/~asl-datasets/ijrr_euroc_mav_dataset/vicon_room2/V2_03_difficult/V2_03_difficult.zip',
}

# Approximate sizes in MB
SIZES = {
    'MH_01_easy': 1786, 'MH_02_easy': 2200, 'MH_03_medium': 1870,
    'MH_04_difficult': 1858, 'MH_05_difficult': 1929,
    'V1_01_easy': 1176, 'V1_02_medium': 1498, 'V1_03_difficult': 1323,
    'V2_01_easy': 968,  'V2_02_medium': 1262, 'V2_03_difficult': 1219,
}


def progress_hook(block_num, block_size, total_size):
    downloaded = block_num * block_size
    pct = min(100, downloaded * 100 / total_size) if total_size > 0 else 0
    mb  = downloaded / 1e6
    print(f"\r  {pct:5.1f}%  {mb:.0f} MB", end='', flush=True)


def download_sequence(seq_name: str, out_dir: Path) -> Path:
    if seq_name not in SEQUENCES:
        raise ValueError(f"Unknown sequence '{seq_name}'. Use --list to see options.")

    url      = SEQUENCES[seq_name]
    zip_path = out_dir / f'{seq_name}.zip'
    seq_path = out_dir / seq_name

    if seq_path.exists():
        print(f"  Already exists: {seq_path}")
        return seq_path

    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"Downloading {seq_name} (~{SIZES.get(seq_name, '?')} MB)...")
    urllib.request.urlretrieve(url, zip_path, reporthook=progress_hook)
    print()

    print(f"Extracting to {seq_path}...")
    with zipfile.ZipFile(zip_path, 'r') as zf:
        zf.extractall(out_dir)

    zip_path.unlink()
    print(f"Done: {seq_path}")
    return seq_path


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--seq',  default='MH_01_easy', choices=list(SEQUENCES))
    parser.add_argument('--out',  default='../data/euroc')
    parser.add_argument('--list', action='store_true')
    args = parser.parse_args()

    if args.list:
        print("Available EuRoC sequences:")
        for name, size in SIZES.items():
            print(f"  {name:<20} ~{size:4d} MB")
    else:
        seq_path = download_sequence(args.seq, Path(args.out))
        print(f"\nRun the front-end on this sequence:")
        print(f"  python feature_tracker.py --euroc {seq_path}")
