# syntax=docker/dockerfile:1
#
# Multi-stage build:
#   - stage 1 ("build") has the compilers and -dev packages, configures with
#     CMake, builds, and runs the tests.
#   - stage 2 ("runtime") is a small image that contains only the runtime
#     libraries and the compiled binary. The build tools never ship.
#
# Build:  docker build -t ba .
# Run:    docker run --rm -v "$PWD:/work" -w /work ba data/noisy-calibrations-and-world-points.json

# ----------------------------------------------------------------------------
FROM ubuntu:24.04 AS build

# Install the build toolchain and the -dev packages (headers + static config).
# --no-install-recommends keeps the layer small; we clean the apt cache after.
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        ninja-build \
        libeigen3-dev \
        libceres-dev \
        libgtest-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src
# Copy only what the build needs (see .dockerignore for what is excluded).
COPY CMakeLists.txt ./
COPY include ./include
COPY src ./src
COPY apps ./apps
COPY tests ./tests

# Configure, build, and run the tests as part of the image build, so a broken
# build or a failing test fails `docker build` loudly.
RUN cmake -S . -B build -G Ninja -DBA_WITH_CERES=ON -DBA_BUILD_TESTS=ON \
    && cmake --build build \
    && ctest --test-dir build --output-on-failure

# ----------------------------------------------------------------------------
FROM ubuntu:24.04 AS runtime

# Only the shared libraries the binary loads at runtime (apt pulls in Ceres'
# own dependencies: glog, SuiteSparse, LAPACK, OpenMP, ...).
RUN apt-get update && apt-get install -y --no-install-recommends \
        libceres4 \
    && rm -rf /var/lib/apt/lists/*

# Copy just the built executable from the build stage.
COPY --from=build /src/build/ba_main /usr/local/bin/ba_main

ENTRYPOINT ["ba_main"]
