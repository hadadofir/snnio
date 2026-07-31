#!/usr/bin/env bash
# Run ORB-SLAM3 (mono_euroc) with the live Pangolin viewer, forwarded to
# your X11 session, instead of headless.
#
# Usage: ./run_viewer.sh [SEQ_NAME] [TIMES_FILE]
#   ./run_viewer.sh                        # MH_01_easy (default)
#   ./run_viewer.sh V1_01_easy V101.txt
#
# Known issue: the container has no GPU passthrough, so Pangolin's GL
# context falls back to software rendering ("libEGL warning: DRI2:
# failed to authenticate" in the log). This makes shutdown crash
# ("free(): corrupted unsorted chunks", exit 139) after a full run —
# harmless, both trajectory files are already written by then, it's a
# GL teardown bug, not a data problem. Not root-caused further since it
# doesn't affect output.
set -euo pipefail
cd "$(dirname "$0")"

if [ -z "${DISPLAY:-}" ]; then
    echo "DISPLAY is not set -- no X11 session in this shell, nothing to forward to." >&2
    exit 1
fi

SEQ="${1:-MH_01_easy}"
TIMES="${2:-MH01.txt}"
IMAGE=snnio-orbslam3:latest

# Lets the containerized process (root, no matching X cookie) open a
# window on your session. Scoped to local (same-machine) connections only.
xhost +local: >/dev/null

docker build -t "$IMAGE" .
docker run --rm \
    -e DISPLAY="$DISPLAY" \
    -e ORBSLAM_VIEWER=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:ro \
    -v "$(cd .. && pwd)/data":/data \
    -w /data \
    "$IMAGE" \
    /opt/ORB_SLAM3/Examples/Monocular/mono_euroc \
        /opt/ORB_SLAM3/Vocabulary/ORBvoc.txt \
        /opt/ORB_SLAM3/Examples/Monocular/EuRoC.yaml \
        "/data/euroc/${SEQ}" \
        "/opt/ORB_SLAM3/Examples/Monocular/EuRoC_TimeStamps/${TIMES}" \
        traj_viewer
