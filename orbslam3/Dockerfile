# ORB-SLAM3 classical SLAM baseline, built for benchmarking against EuRoC
# before the RTL/SNN acceleration work. Runs headless by default; the
# Pangolin viewer can be turned on at runtime with -e ORBSLAM_VIEWER=1
# (see mono_euroc.cc patch below) if the container is given access to
# the host's X11 socket. Built with frame pointers + debug symbols and
# ORB-SLAM3's own REGISTER_TIMES instrumentation enabled, so the image
# doubles as a profiling build (perf call-graphs, per-stage timing) —
# see orbslam3/README.md for how to use both.
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

# jammy's libopencv-dev is 4.5.4, satisfying ORB-SLAM3's hard
# find_package(OpenCV 4.4) requirement without building OpenCV from source.
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential cmake git wget ca-certificates pkg-config \
    libeigen3-dev libopencv-dev \
    libgl1-mesa-dev libwayland-dev libxkbcommon-dev wayland-protocols libegl1-mesa-dev \
    libepoxy-dev libglew-dev ninja-build \
    libjpeg-dev libpng-dev \
    libavcodec-dev libavutil-dev libavformat-dev libswscale-dev libavdevice-dev \
    python3 python3-dev \
    && rm -rf /var/lib/apt/lists/*

# ---- Pangolin (ORB-SLAM3's viewer dependency; not packaged by apt) ----
WORKDIR /opt
RUN git clone --depth 1 --branch v0.9.5 https://github.com/stevenlovegrove/Pangolin.git && \
    cd Pangolin && mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release && \
    make -j2 && \
    make install && \
    ldconfig

# DBoW2 headers use Boost.Serialization, and ORB-SLAM3 itself links
# -lboost_serialization -lcrypto (SerializationUtils / Atlas save-load).
RUN apt-get update && apt-get install -y --no-install-recommends \
    libboost-serialization-dev libssl-dev \
    && rm -rf /var/lib/apt/lists/*

# perf (per-function CPU call-graph profiling) + GNU time (peak RSS/CPU%
# via `time -v`). linux-tools-generic pulls whatever perf build jammy's
# apt has; it doesn't need to match the host kernel exactly for userspace
# call-graph sampling (verified: works fine against a 7.x host kernel
# despite apt only having a 5.15.x perf package). perf itself needs the
# container run with --cap-add=SYS_ADMIN --cap-add=SYS_PTRACE at `docker
# run` time — this host's kernel.perf_event_paranoid=4 blocks it otherwise,
# even for root-in-container, without those capabilities.
RUN apt-get update && apt-get install -y --no-install-recommends \
    linux-tools-generic linux-tools-common time \
    && rm -rf /var/lib/apt/lists/*

# ---- ORB-SLAM3 ----
WORKDIR /opt
RUN git clone --depth 1 https://github.com/UZ-SLAMLab/ORB_SLAM3.git
WORKDIR /opt/ORB_SLAM3

# Bundled Thirdparty libs, built individually (not via build.sh) so each
# -j is capped at 2 — this host has 4 cores / ~3GB free RAM, and an
# uncapped `make -j` on g2o's templated C++ risks OOM or swap-thrashing.
# -fno-omit-frame-pointer -g: these get linked into the main ORB-SLAM3
# binary (DBoW2 place recognition, g2o bundle adjustment), so without
# frame pointers here too, perf call-graphs would go dark the moment a
# hot stage like LBA calls into g2o.
RUN cd Thirdparty/DBoW2 && mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-fno-omit-frame-pointer -g" && make -j2
RUN cd Thirdparty/g2o && mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-fno-omit-frame-pointer -g" && make -j2
RUN cd Thirdparty/Sophus && mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-fno-omit-frame-pointer -g" && make -j2

RUN cd Vocabulary && tar -xf ORBvoc.txt.tar.gz

# Pangolin v0.9.5's bundled sigslot header needs C++14 (decay_t, auto
# lambda params); ORB-SLAM3's CMakeLists hardcodes -std=c++11, which
# fails to compile System.cc/Viewer.cc/MapDrawer.cc/FrameDrawer.cc
# against it. Bump to C++14 (a strict superset, safe for this codebase).
RUN sed -i 's/-std=c++11/-std=c++14/g' CMakeLists.txt

# mono_euroc.cc hardcodes the Pangolin viewer off (System(..., false)).
# Make it a runtime toggle instead: ORBSLAM_VIEWER=1 (any non-empty
# value) turns it on. Off by default so headless runs are unaffected.
RUN sed -i 's/#include<iostream>/#include<iostream>\n#include<cstdlib>/' Examples/Monocular/mono_euroc.cc && \
    sed -i 's/ORB_SLAM3::System SLAM(argv\[1\],argv\[2\],ORB_SLAM3::System::MONOCULAR, false);/bool bUseViewer = (std::getenv("ORBSLAM_VIEWER") != nullptr);\n    ORB_SLAM3::System SLAM(argv[1],argv[2],ORB_SLAM3::System::MONOCULAR, bUseViewer);/' Examples/Monocular/mono_euroc.cc

# -DREGISTER_TIMES turns on ORB-SLAM3's own per-stage timing
# instrumentation (already written throughout Tracking.cc/
# LocalMapping.cc, just never compiled in): ORB extraction, pose
# prediction, track-local-map, new-KF decision, and on the local
# mapping thread, KF insertion/MP culling/MP creation/LBA/KF culling.
# Printed to stdout and ExecMean.txt on shutdown. Zero runtime cost
# when a run doesn't care about it — it's all just accumulated stats.
#
# -j1, not -j2: Optimizer.cc (dense g2o+Eigen template instantiation,
# the heaviest TU in this codebase) OOM-killed cc1plus at -j2 once -g
# was added — the Thirdparty libs compile fine at -j2 with the same
# flags, this is specific to this one build's peak per-file memory.
RUN mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS="-fno-omit-frame-pointer -g -DREGISTER_TIMES" && make -j1

CMD ["/bin/bash"]
