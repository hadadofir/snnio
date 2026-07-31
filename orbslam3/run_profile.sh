#!/usr/bin/env bash
# Profile ORB-SLAM3 (mono_euroc) on an EuRoC sequence: ORB-SLAM3's own
# per-stage CPU timing (REGISTER_TIMES), a perf call-graph, and
# whole-process peak RSS/CPU%. Use this to see which pipeline stage is
# actually worth porting to RTL, not just "is it slow overall".
#
# Usage: ./run_profile.sh [SEQ_NAME] [TIMES_FILE]
#   ./run_profile.sh                        # MH_01_easy (default)
#   ./run_profile.sh V1_01_easy V101.txt
set -euo pipefail
cd "$(dirname "$0")"

SEQ="${1:-MH_01_easy}"
TIMES="${2:-MH01.txt}"
IMAGE=snnio-orbslam3:latest
OUT="/data/profile_${SEQ}"

docker build -t "$IMAGE" .

# perf needs SYS_ADMIN+SYS_PTRACE on this host (kernel.perf_event_paranoid=4
# blocks it otherwise, even for root-in-container).
docker run --rm \
    --cap-add=SYS_ADMIN --cap-add=SYS_PTRACE \
    -v "$(cd .. && pwd)/data":/data \
    -w /data \
    "$IMAGE" \
    bash -c "
        mkdir -p '$OUT' && cd '$OUT'
        PERF=\$(ls /usr/lib/linux-tools/*/perf | head -1)
        /usr/bin/time -v \"\$PERF\" record -g -o perf.data -- \\
            /opt/ORB_SLAM3/Examples/Monocular/mono_euroc \\
            /opt/ORB_SLAM3/Vocabulary/ORBvoc.txt \\
            /opt/ORB_SLAM3/Examples/Monocular/EuRoC.yaml \\
            /data/euroc/${SEQ} \\
            /opt/ORB_SLAM3/Examples/Monocular/EuRoC_TimeStamps/${TIMES} \\
            traj 2> time_and_run.log
        \"\$PERF\" report -i perf.data --stdio > perf_report.txt
    "

echo
echo "Results in data/profile_${SEQ}/:"
echo "  ExecMean.txt      - ORB-SLAM3's own per-stage timing (mean+-std, ms) -- start here"
echo "  perf_report.txt   - per-function CPU call-graph"
echo "  time_and_run.log  - peak RSS / CPU% / wall time (from 'time -v'), plus full mono_euroc stdout"
echo "  perf.data         - raw perf data; explore interactively with:"
echo "                      perf report -i data/profile_${SEQ}/perf.data"
