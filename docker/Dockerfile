# =============================================================================
# SLAMForge — command-line image
# =============================================================================
# Build:
#   docker build -t slamforge -f docker/Dockerfile .
#
# Run:
#   docker run --rm -v "$(pwd)/data:/data" slamforge run \
#       --config /usr/local/share/slamforge/config/kitti.yaml \
#       --input /data/images --output /data/trajectory.txt

# ── Build stage ───────────────────────────────────────────────────────────────
FROM ubuntu:22.04 AS build

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        git \
        ninja-build \
        libceres-dev \
        libeigen3-dev \
        libopencv-dev \
        libyaml-cpp-dev \
    && rm -rf /var/lib/apt/lists/*

COPY . /src
RUN cmake -S /src -B /build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
        -DSLAMFORGE_BUILD_TESTS=OFF \
        -DSLAMFORGE_BUILD_APPS=ON \
    && cmake --build /build \
    && cmake --install /build

# ── Runtime stage ─────────────────────────────────────────────────────────────
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        libceres2 \
        libopencv-calib3d4.5d \
        libopencv-core4.5d \
        libopencv-features2d4.5d \
        libopencv-imgcodecs4.5d \
        libopencv-imgproc4.5d \
        libopencv-video4.5d \
        libopencv-videoio4.5d \
        libyaml-cpp0.7 \
        python3 \
        python3-numpy \
    && rm -rf /var/lib/apt/lists/*

COPY --from=build /usr/local /usr/local

WORKDIR /workspace
ENTRYPOINT ["/usr/local/bin/slamforge_cli"]
CMD ["--help"]
