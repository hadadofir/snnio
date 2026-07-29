# ORB-SLAM3 classical SLAM baseline, built for benchmarking against EuRoC
# before the RTL/SNN acceleration work. Headless (no X11/Pangolin viewer
# forwarding) — dataset runs only, not interactive visualization.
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

# ---- ORB-SLAM3 ----
WORKDIR /opt
RUN git clone --depth 1 https://github.com/UZ-SLAMLab/ORB_SLAM3.git
WORKDIR /opt/ORB_SLAM3

# Bundled Thirdparty libs, built individually (not via build.sh) so each
# -j is capped at 2 — this host has 4 cores / ~3GB free RAM, and an
# uncapped `make -j` on g2o's templated C++ risks OOM or swap-thrashing.
RUN cd Thirdparty/DBoW2 && mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2
RUN cd Thirdparty/g2o && mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2
RUN cd Thirdparty/Sophus && mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2

RUN cd Vocabulary && tar -xf ORBvoc.txt.tar.gz

# Pangolin v0.9.5's bundled sigslot header needs C++14 (decay_t, auto
# lambda params); ORB-SLAM3's CMakeLists hardcodes -std=c++11, which
# fails to compile System.cc/Viewer.cc/MapDrawer.cc/FrameDrawer.cc
# against it. Bump to C++14 (a strict superset, safe for this codebase).
RUN sed -i 's/-std=c++11/-std=c++14/g' CMakeLists.txt

RUN mkdir build && cd build && \
    cmake .. -DCMAKE_BUILD_TYPE=Release && make -j2

CMD ["/bin/bash"]
