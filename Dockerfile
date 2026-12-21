# TRAVEL (RA-L 2022): traversable ground + above-ground object segmentation
# for 3D LiDAR scans. Headless replication image: C++ core (header-only),
# the standalone CLI example, the regression harness and the Python bindings
# (travel-seg, pybind11), built from this checkout. No ROS is needed for the
# demo (the ROS 2 wrapper in ros/ is not built here).
#
# Build (at most 3 compile jobs):
#   docker build --progress=plain -t osrr/url-kaist__travel:demo .
#
# Demo (CPU only). With a RELLIS-3D subset fetched by docker/fetch_rellis.py
# mounted at /data (SemanticKITTI layout <seq>/velodyne, <seq>/labels):
#   docker run --rm \
#     -v <data>/rellis_ds50:/data:ro osrr/url-kaist__travel:demo
# Without a mount, the demo downloads a small subset (every 500th scan,
# 30 scans) from Hugging Face with HTTP range requests.
#
# Optional: mount the authors' KITTI regression fixture (test-data-v1 release
# asset kitti00_000000.bin) with -v <file>:/fixtures/kitti00_000000.bin:ro
# to also run the bit-identical regression test against
# cpp/tests/data/kitti00_000000_gold.bin.
#
# Environment: OUT_DIR (output folder, default: a new temporary directory),
#   MIN_PRECISION / MIN_RECALL (pass criterion in percent, default 80 / 80),
#   STRIDE (scan stride for the automatic download, default 500).

FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive \
    MAKEFLAGS=-j3 \
    CMAKE_BUILD_PARALLEL_LEVEL=3 \
    PIP_NO_CACHE_DIR=1 \
    PYTHONUNBUFFERED=1

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential cmake git ca-certificates libeigen3-dev \
      python3 python3-dev python3-pip \
 && rm -rf /var/lib/apt/lists/*

# python/CMakeLists.txt fetches pybind11 at GIT_TAG master; pin a release
# instead and hand it to FetchContent as a local source directory.
RUN git clone --depth 1 --branch v2.13.6 https://github.com/pybind/pybind11.git /opt/pybind11

RUN python3 -m pip install "numpy==1.26.4" "scikit-build-core==0.10.7" "pybind11==2.13.6" \
      "pytest==8.3.3" "remotezip==0.12.3"

COPY . /opt/travel
WORKDIR /opt/travel

# C++ core + standalone example + regression harness.
RUN cmake -S cpp/travel -B /opt/build -DCMAKE_BUILD_TYPE=Release \
      -DTRAVEL_BUILD_EXAMPLES=ON -DTRAVEL_BUILD_TESTS=ON -DUSE_CCACHE=OFF \
 && cmake --build /opt/build -j3

# Python bindings (scikit-build-core), against the local cpp/travel tree.
RUN SKBUILD_CMAKE_ARGS="-DFETCHCONTENT_SOURCE_DIR_PYBIND11=/opt/pybind11;-DFETCHCONTENT_FULLY_DISCONNECTED=ON" \
      python3 -m pip install --no-build-isolation -v ./python \
 && cd / && python3 -c "import travel_seg; print('travel_seg', travel_seg.__version__)"

RUN useradd -m -u 1000 travel && chmod 0755 docker/run_demo.sh
USER travel
WORKDIR /home/travel
CMD ["/opt/travel/docker/run_demo.sh"]
