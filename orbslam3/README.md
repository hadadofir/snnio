# ORB-SLAM3 classical baseline

This is the classical SLAM accuracy baseline for the project, per the roadmap
(classical baseline → RTL benchmark → SNN work). It builds
[ORB-SLAM3](https://github.com/UZ-SLAMLab/ORB_SLAM3) in Docker, runs it
monocular against an EuRoC MAV sequence, and scores the result against
ground truth with [evo](https://github.com/MichaelGrupp/evo).

All commands below assume your shell is at the repo root
(`~/ofir/snnio`) unless stated otherwise.

## 1. One-time setup

### Docker permissions
You need to be in the `docker` group:
```
sudo usermod -aG docker $USER
```
then **log out and back in** (or open a fresh terminal — `newgrp docker`
only affects the shell that runs it, not your normal login shell).

### Resource note
The Dockerfile caps all C++ builds at `make -j2` on purpose. This machine
has 4 cores and typically only ~3GB free RAM; g2o/ORB-SLAM3's templated C++
can use 1.5GB+ per compiler job, so an uncapped `-j$(nproc)` risks OOM or
long swap-thrashing. If you're building on a beefier machine you can raise
this in `Dockerfile`, but there's no need to.

### Python env (for the dataset downloader and evo)
```
source .venv/bin/activate
pip install -r requirements.txt   # includes evo
```

## 2. Build the ORB-SLAM3 Docker image

```
cd orbslam3
docker build -t snnio-orbslam3:latest .
```

Takes a while (Pangolin + DBoW2 + g2o + Sophus + ORB-SLAM3 itself, all from
source). Base image is **Ubuntu 22.04**, not 20.04 — deliberately, because
ORB-SLAM3's `CMakeLists.txt` hard-requires `OpenCV >= 4.4` and 22.04's apt
package is 4.5.4 (20.04's is only 4.2, which fails the build). No display/
X11 is set up — this is a headless build, dataset-processing only, not for
watching the Pangolin viewer live.

Verify it worked:
```
docker run --rm snnio-orbslam3:latest bash -c 'ls lib/ && ./Examples/Monocular/mono_euroc'
```
Should print `libORB_SLAM3.so` and the `mono_euroc` usage message.

### Gotchas already fixed in the Dockerfile (context, not action needed)
- **`libboost-serialization-dev` / `libssl-dev`**: not obvious from
  ORB-SLAM3's docs, but `DBoW2` headers use Boost.Serialization and the
  main library links `-lboost_serialization -lcrypto`. Missing these fails
  the build with a `boost/serialization/serialization.hpp: No such file`
  error or a link error, respectively.
- **C++14, not C++11**: ORB-SLAM3's `CMakeLists.txt` hardcodes
  `-std=c++11`, but Pangolin v0.9.5's bundled `sigslot` header needs C++14
  (`decay_t`, `auto` lambda params, etc). The Dockerfile `sed`-patches this
  to C++14 (a strict superset, safe for this codebase) right before the
  final build step.

## 3. Get an EuRoC sequence

```
source .venv/bin/activate
python vio_classical/download_euroc.py --seq MH_01_easy
```

**Important — this dataset's hosting changed in 2025/2026.** The old
per-sequence host (`robotics.ethz.ch/~asl-datasets`) is dead. EuRoC now
lives on the [ETH Research Collection](https://doi.org/10.3929/ethz-b-000690084)
as three bundles — `machine_hall.zip` (~12.7GB, all 5 MH sequences),
`vicon_room1.zip` (~6GB, all 3 V1 sequences), `vicon_room2.zip` (~6GB, all
3 V2 sequences). `download_euroc.py` was rewritten to handle this: **the
first sequence you request from a bundle downloads and caches the whole
bundle** in `data/euroc/_bundles/`; every later sequence from the same
bundle group extracts from that cached copy for free (no re-download). So
e.g. `--seq MH_02_easy` after `MH_01_easy` is fast — the bundle's already
there.

`--list` shows the bundle groupings and sizes:
```
python vio_classical/download_euroc.py --list
```

Result lands at `data/euroc/<seq_name>/mav0/...` (images, IMU, ground
truth CSV) — same layout the old per-sequence zips used.

## 4. Run ORB-SLAM3 (monocular) on a sequence

```
docker run --rm \
  -v "$(pwd)/data":/data \
  -w /data \
  snnio-orbslam3:latest \
  bash -c '/opt/ORB_SLAM3/Examples/Monocular/mono_euroc \
    /opt/ORB_SLAM3/Vocabulary/ORBvoc.txt \
    /opt/ORB_SLAM3/Examples/Monocular/EuRoC.yaml \
    /data/euroc/MH_01_easy \
    /opt/ORB_SLAM3/Examples/Monocular/EuRoC_TimeStamps/MH01.txt \
    mh01_traj'
```

For a different sequence, swap `MH_01_easy` → `<seq_name>` and
`EuRoC_TimeStamps/MH01.txt` → the matching file (`MH02.txt`, `V101.txt`,
etc. — see `docker run --rm snnio-orbslam3:latest ls Examples/Monocular/EuRoC_TimeStamps/`).

Output: `data/f_mh01_traj.txt` (full trajectory, one pose per tracked
frame) and `data/kf_mh01_traj.txt` (keyframes only), both TUM format
(`timestamp tx ty tz qx qy qz qw`). **These come out owned by `root`**
(container runs as root, writes through the bind mount) — you can read
them but need `sudo` to delete/overwrite in place.

`orbslam3/run.sh` drops you into an interactive shell in the container
with `data/` mounted at `/data`, if you'd rather poke around by hand.

### Gotchas already worked around above (context, not action needed)
- **Sequence path**: `mono_euroc` appends `/mav0/cam0/data` to the
  sequence-folder argument itself — pass the sequence *root*
  (`/data/euroc/MH_01_easy`), not `.../mav0/cam0/data`, or the path gets
  doubled and every image fails to load.
- **Trajectory-name argument**: it's a bare string, string-concatenated
  with `f_`/`kf_` prefixes — not a path. Pass something with a `/` in it
  (e.g. `/data/mh01_traj`) and it silently writes to a bogus relative
  location inside the container that's gone once `--rm` cleans up. Use a
  bare name (`mh01_traj`) and `-w /data` so it lands where you want.

## 5. Evaluate against ground truth (evo)

ORB-SLAM3's saved trajectory timestamps are **raw nanoseconds** (same
units as the EuRoC ground-truth CSV's own timestamp column), but evo's
`euroc` ground-truth reader converts to seconds internally while its
generic TUM-format reader (used for `f_mh01_traj.txt`) does not — so
comparing them directly finds zero matching timestamps. Convert first:

```
python3 -c "
for name in ['f_mh01_traj', 'kf_mh01_traj']:
    src = f'data/{name}.txt'
    dst = f'orbslam3/eval/{name}_sec.txt'
    with open(src) as fin, open(dst, 'w') as fout:
        for line in fin:
            parts = line.split()
            if not parts: continue
            fout.write(f'{float(parts[0])*1e-9:.9f} ' + ' '.join(parts[1:]) + '\n')
"
```

Then run APE (Absolute Pose Error):
```
evo_ape euroc \
  data/euroc/MH_01_easy/mav0/state_groundtruth_estimate0/data.csv \
  orbslam3/eval/f_mh01_traj_sec.txt \
  -as -v \
  --save_plot orbslam3/eval/mh01_ape.pdf \
  --save_results orbslam3/eval/mh01_ape.zip
```
`-a` = Umeyama alignment, `-s` = also correct scale — both required for
monocular, which has no absolute scale.

If this is a fresh machine and evo crashes after printing the numbers with
`ModuleNotFoundError: No module named 'tkinter'`: evo defaults to the
`TkAgg` plot backend, which needs `tkinter` (not installed by default, and
irrelevant anyway on a headless box). Fix once:
```
evo_config set plot_backend Agg
```
(persists in `~/.evo/settings.json`.)

## 6. Where results live

| Path | What |
|---|---|
| `data/f_mh01_traj.txt`, `data/kf_mh01_traj.txt` | Raw ORB-SLAM3 output (nanosecond timestamps, root-owned) |
| `orbslam3/eval/*_sec.txt` | Same, timestamps converted to seconds for evo |
| `orbslam3/eval/mh01_ape.pdf` | APE error plot |
| `orbslam3/eval/mh01_ape.zip` | Full evo results bundle — reopen with `evo_res orbslam3/eval/mh01_ape.zip -p` |
| `data/euroc/_bundles/*.zip` | Cached raw dataset bundles (multi-GB, not tracked in git — see `.gitignore`) |

## 7. Current result (MH_01_easy, monocular)

| | value (m) |
|---|---|
| RMSE | 0.0381 |
| mean | 0.0318 |
| median | 0.0256 |
| std | 0.0211 |
| min / max | 0.0027 / 0.0917 |

3638/3679 poses matched to ground truth, recovered scale ≈4.98.

For context — the ORB-SLAM3 paper's own Table II reports **1.6cm** for this
sequence (median of 10 runs on a dedicated workstation), but an independent
2024 re-run ([Lebedev et al., ISPRS Archives](https://isprs-archives.copernicus.org/articles/XLVIII-2-W5-2024/101/2024/isprs-archives-XLVIII-2-W5-2024-101-2024.pdf),
also using evo) got **3.5cm** on much stronger hardware than this machine.
Our 3.81cm lands right next to that independent number. This is a known,
reproducible pattern, not a bug in this setup — nobody outside the original
authors seems to reproduce the paper's 1.6cm. Don't chase that number.

## 8. Natural next steps (not done yet)

- RPE (relative/drift-rate error) via `evo_rpe euroc ...` — complements APE.
- Other Machine Hall sequences (MH_02..MH_05) are effectively free to
  pull now, since `machine_hall.zip` is already cached locally.
- Wrap steps 4-5 into a single script — right now it's manual, and the
  ns→s conversion + evo invocation will get repeated for every sequence.
- RTL/hardware acceleration phase (per the project roadmap) targets the
  front-end (FAST/LK/ORB feature extraction) specifically, not backend
  graph optimization (loop closing, global BA) — those are irregular/
  graph-structured and poor RTL fits.
