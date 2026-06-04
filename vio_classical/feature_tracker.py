"""
Classical VIO front-end: FAST corners + Lucas-Kanade optical flow + ORB descriptors.

This is the software reference implementation that will be ported to RTL.
Each function is written to mirror the hardware block it represents:
  - detect_corners()  →  FAST corner detector (7-line buffer + 16 comparators)
  - track_features()  →  LK optical flow engine (Sobel + patch accumulate + 2x2 solve)
  - extract_orb()     →  ORB descriptor (bilinear patch rotation + 256 comparisons)

Data: EuRoC MAV dataset (standard VIO benchmark, stereo camera + IMU at 20 Hz).
      Download: https://rpg.ifi.uzh.ch/docs/IJRR17_Burri.pdf  or via script below.

Usage:
    python feature_tracker.py [--euroc PATH_TO_EUROC_SEQUENCE]
    python feature_tracker.py --demo   # run on built-in synthetic sequence
"""

import argparse
import time
from pathlib import Path

import cv2
import numpy as np


# ─── FAST Corner Detector ────────────────────────────────────────────────────
def detect_corners(img: np.ndarray,
                   threshold: int = 20,
                   max_features: int = 500) -> np.ndarray:
    """
    Detect FAST corners in a grayscale image.

    Hardware mapping (per the VIO SLAM architecture doc):
      - 7-line buffer (sliding window)
      - 16-element comparator array (Bresenham circle)
      - Contiguous segment detector (9-of-16 rule)
      - Non-maximum suppression (3x3 window)

    Returns: (N, 2) array of (x, y) corner coordinates
    """
    fast = cv2.FastFeatureDetector_create(threshold=threshold,
                                          nonmaxSuppression=True)
    kps = fast.detect(img, None)

    # Sort by response strength, keep top-N
    kps = sorted(kps, key=lambda k: k.response, reverse=True)[:max_features]

    if not kps:
        return np.empty((0, 2), dtype=np.float32)

    pts = np.array([kp.pt for kp in kps], dtype=np.float32)  # (N, 2)
    return pts


# ─── Lucas-Kanade Optical Flow ───────────────────────────────────────────────
def track_features(prev_img: np.ndarray,
                   curr_img: np.ndarray,
                   prev_pts: np.ndarray,
                   win_size: int = 21,
                   max_iter: int = 30) -> tuple[np.ndarray, np.ndarray]:
    """
    Track feature points from prev_img to curr_img using pyramidal LK.

    Hardware mapping:
      - Sobel Ix, Iy gradient computation (3x3 kernel, streamable)
      - 21x21 patch accumulator for H matrix (ΣIx², ΣIy², ΣIxIy)
      - 2x2 matrix solve: [dx, dy] = -H⁻¹ · b
      - Iterated 3-5 times per feature

    Returns:
      curr_pts: (N, 2) tracked positions in current frame
      status:   (N,) bool mask — True if tracking succeeded
    """
    if prev_pts.shape[0] == 0:
        return prev_pts.copy(), np.array([], dtype=bool)

    lk_params = dict(
        winSize=(win_size, win_size),
        maxLevel=3,               # 3-level Gaussian pyramid
        criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, max_iter, 0.01),
    )

    curr_pts, status, _ = cv2.calcOpticalFlowPyrLK(
        prev_img, curr_img, prev_pts[:, None, :], None, **lk_params
    )

    curr_pts = curr_pts[:, 0, :]       # (N, 2)
    status   = status[:, 0].astype(bool)
    return curr_pts, status


# ─── ORB Descriptor Extraction ───────────────────────────────────────────────
def extract_orb(img: np.ndarray,
                pts: np.ndarray) -> tuple[list, np.ndarray]:
    """
    Extract ORB descriptors at given keypoint locations.

    Hardware mapping:
      - Bilinear interpolation for patch rotation (4 DSPs)
      - 256 predefined pixel-pair comparisons → 256-bit descriptor
      - Hamming distance matching: XOR256 + popcount

    Returns:
      kps:   list of cv2.KeyPoint
      descs: (N, 32) uint8 array  (256 bits = 32 bytes per descriptor)
    """
    orb = cv2.ORB_create(nfeatures=len(pts), fastThreshold=0)

    kps = [cv2.KeyPoint(float(p[0]), float(p[1]), 7) for p in pts]
    kps, descs = orb.compute(img, kps)

    if descs is None:
        descs = np.empty((0, 32), dtype=np.uint8)

    return kps, descs


# ─── Simple EKF State ────────────────────────────────────────────────────────
class SimpleVOState:
    """
    Minimal visual odometry state: accumulates pose from essential-matrix-based
    motion estimation.  Not full VIO (no IMU), but establishes the back-end
    interface that will later receive front-end output from the FPGA.
    """

    def __init__(self, K: np.ndarray):
        self.K   = K                           # 3x3 camera intrinsics
        self.R   = np.eye(3)                   # rotation  (world ← camera)
        self.t   = np.zeros((3, 1))            # translation
        self.trajectory: list[np.ndarray] = [self.t.copy()]

    def update(self, pts1: np.ndarray, pts2: np.ndarray) -> bool:
        """Estimate relative pose from matched point pairs (pixels)."""
        if len(pts1) < 8:
            return False

        E, mask = cv2.findEssentialMat(pts2, pts1, self.K,
                                        method=cv2.RANSAC, prob=0.999,
                                        threshold=1.0)
        if E is None:
            return False

        _, R, t, _ = cv2.recoverPose(E, pts2, pts1, self.K, mask=mask)
        self.R = R @ self.R
        self.t = self.t + self.R.T @ t          # scale unknown (monocular)
        self.trajectory.append(self.t.copy())
        return True


# ─── Pipeline ────────────────────────────────────────────────────────────────
def run_on_sequence(images: list[np.ndarray],
                    K: np.ndarray,
                    show: bool = False) -> list[dict]:
    """
    Run the full classical VIO front-end on an image sequence.

    Returns per-frame timing breakdown (mirrors what FPGA profiling will show).
    """
    vo = SimpleVOState(K)
    prev_img = None
    prev_pts = None
    timings  = []

    for i, img in enumerate(images):
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) if img.ndim == 3 else img
        frame_times: dict[str, float] = {'frame': i}

        # ── Feature detection ───────────────────────────────────────────────
        t0 = time.perf_counter()
        pts = detect_corners(gray)
        frame_times['detect_ms'] = (time.perf_counter() - t0) * 1e3

        # ── Feature tracking ────────────────────────────────────────────────
        if prev_img is not None and prev_pts is not None and len(prev_pts) > 0:
            t0 = time.perf_counter()
            curr_pts, status = track_features(prev_img, gray, prev_pts)
            frame_times['track_ms'] = (time.perf_counter() - t0) * 1e3

            good_prev = prev_pts[status]
            good_curr = curr_pts[status]
            frame_times['tracked'] = int(status.sum())

            # ── Pose estimation ─────────────────────────────────────────────
            t0 = time.perf_counter()
            vo.update(good_prev, good_curr)
            frame_times['pose_ms'] = (time.perf_counter() - t0) * 1e3

            if show:
                vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
                for p1, p2 in zip(good_prev.astype(int), good_curr.astype(int)):
                    cv2.line(vis, tuple(p1), tuple(p2), (0, 255, 0), 1)
                    cv2.circle(vis, tuple(p2), 3, (0, 0, 255), -1)
                cv2.imshow('tracks', vis)
                if cv2.waitKey(1) & 0xFF == ord('q'):
                    break
        else:
            frame_times['track_ms'] = 0.0
            frame_times['tracked']  = 0
            frame_times['pose_ms']  = 0.0

        # ── ORB (optional — needed for loop closure / re-localisation) ──────
        t0 = time.perf_counter()
        _, descs = extract_orb(gray, pts)
        frame_times['orb_ms']   = (time.perf_counter() - t0) * 1e3
        frame_times['features'] = len(pts)

        timings.append(frame_times)
        prev_img = gray
        prev_pts = pts

        print(f"Frame {i:4d}  features={frame_times['features']:3d}  "
              f"tracked={frame_times.get('tracked', '-'):>3}  "
              f"detect={frame_times['detect_ms']:.1f}ms  "
              f"track={frame_times['track_ms']:.1f}ms  "
              f"pose={frame_times['pose_ms']:.1f}ms  "
              f"orb={frame_times['orb_ms']:.1f}ms")

    if show:
        cv2.destroyAllWindows()

    return timings


# ─── Synthetic Demo Sequence ─────────────────────────────────────────────────
def make_synthetic_sequence(n_frames: int = 60,
                             width: int = 752,
                             height: int = 480) -> tuple[list[np.ndarray], np.ndarray]:
    """
    Generate a synthetic textured sequence with a moving camera.
    Useful for benchmarking without needing the EuRoC dataset.
    """
    rng = np.random.default_rng(42)

    # Random texture (simulates a wall / floor)
    texture = rng.integers(30, 220, (height * 4, width * 4), dtype=np.uint8)
    texture = cv2.GaussianBlur(texture, (5, 5), 0)

    images = []
    tx, ty = 0.0, 0.0

    for _ in range(n_frames):
        tx += rng.normal(0, 3)    # random walk in x
        ty += rng.normal(0, 1)    # random walk in y

        x0 = int(np.clip(tx + width,  0, width  * 3))
        y0 = int(np.clip(ty + height, 0, height * 3))
        frame = texture[y0:y0 + height, x0:x0 + width].copy()

        # Add a bit of noise to simulate sensor noise
        noise = rng.integers(-10, 10, frame.shape, dtype=np.int16)
        frame = np.clip(frame.astype(np.int16) + noise, 0, 255).astype(np.uint8)
        images.append(frame)

    # EuRoC-like intrinsics (MH_01 cam0)
    K = np.array([[458.654, 0,       367.215],
                  [0,       457.296, 248.375],
                  [0,       0,       1.0    ]], dtype=np.float64)

    return images, K


# ─── EuRoC Dataset Loader ────────────────────────────────────────────────────
def load_euroc_sequence(seq_path: str,
                         max_frames: int = 200) -> tuple[list[np.ndarray], np.ndarray]:
    """
    Load images from a local EuRoC sequence directory.

    Expected layout (standard EuRoC structure):
        seq_path/
            mav0/
                cam0/
                    data/
                        <timestamp>.png  ...
                    sensor.yaml
    """
    from pathlib import Path
    import yaml

    seq = Path(seq_path)
    img_dir = seq / 'mav0' / 'cam0' / 'data'
    yaml_path = seq / 'mav0' / 'cam0' / 'sensor.yaml'

    if not img_dir.exists():
        raise FileNotFoundError(f"EuRoC image directory not found: {img_dir}")

    img_files = sorted(img_dir.glob('*.png'))[:max_frames]
    images = [cv2.imread(str(f), cv2.IMREAD_GRAYSCALE) for f in img_files]

    # Load intrinsics
    K = np.eye(3, dtype=np.float64)
    if yaml_path.exists():
        with open(yaml_path) as f:
            data = yaml.safe_load(f)
        intr = data.get('intrinsics', [458.654, 457.296, 367.215, 248.375])
        K = np.array([[intr[0], 0,       intr[2]],
                      [0,       intr[1], intr[3]],
                      [0,       0,       1.0    ]])

    print(f"Loaded {len(images)} frames from {seq_path}")
    return images, K


# ─── Timing Report ───────────────────────────────────────────────────────────
def print_timing_report(timings: list[dict]) -> None:
    """Print per-block timing summary — this is the profiling basis for FPGA targeting."""
    if not timings:
        return

    keys = ['detect_ms', 'track_ms', 'orb_ms', 'pose_ms']
    print("\n─── Timing Summary (mean over all frames) ───")
    total = 0.0
    for k in keys:
        vals = [t[k] for t in timings if k in t]
        if vals:
            mean = np.mean(vals)
            total += mean
            print(f"  {k:<15} {mean:6.2f} ms  ({mean/total*100 if total else 0:.0f}%)")
    print(f"  {'TOTAL':<15} {total:6.2f} ms  → {1000/total:.0f} fps potential")

    print("\n  NOTE: front-end (detect + track + orb) = "
          f"{(np.mean([t.get('detect_ms',0) + t.get('track_ms',0) + t.get('orb_ms',0) for t in timings])):.2f} ms")
    print("        FPGA acceleration targets this block → 10-50x speedup expected")


# ─── Main ─────────────────────────────────────────────────────────────────────
if __name__ == '__main__':
    parser = argparse.ArgumentParser(description='Classical VIO front-end benchmark')
    parser.add_argument('--euroc',  type=str, default=None,
                        help='Path to EuRoC sequence root (e.g. MH_01_easy)')
    parser.add_argument('--frames', type=int, default=200)
    parser.add_argument('--show',   action='store_true', help='Display tracks')
    args = parser.parse_args()

    if args.euroc:
        images, K = load_euroc_sequence(args.euroc, max_frames=args.frames)
    else:
        print("No EuRoC path given — running synthetic demo sequence")
        print("To use real data: python feature_tracker.py --euroc /path/to/MH_01_easy")
        print()
        images, K = make_synthetic_sequence(n_frames=args.frames)

    timings = run_on_sequence(images, K, show=args.show)
    print_timing_report(timings)
