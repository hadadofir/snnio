#!/usr/bin/env bash
# Build (if needed) and drop into the ORB-SLAM3 container, with the
# project's data/ dir (EuRoC downloads land here via
# vio_classical/download_euroc.py) mounted at /data.
set -euo pipefail
cd "$(dirname "$0")"

IMAGE=snnio-orbslam3:latest

docker build -t "$IMAGE" .
docker run -it --rm \
    -v "$(cd .. && pwd)/data:/data" \
    "$IMAGE" \
    bash
