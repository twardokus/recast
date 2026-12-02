# Copyright (c) 2027 Geoff Twardokus, Deze Lyu, and Hanif Rahbari
#
# Reproducible environment for RECAST and paper-results/.
#
#   docker build -t recast .
#   docker run --rm -v "$PWD/paper-results/out:/recast/paper-results/out" recast \
#       python3 paper-results/reproduce.py --quick
#
# SUMO is pinned to the exact commit used to produce the published numbers.

# ---------------------------------------------------------------------------- SUMO
FROM ubuntu:24.04 AS sumo

# v1_28_0-89-g79e42b50b22
ARG SUMO_COMMIT=79e42b50b221eeab8379b7e7513786a0c0bcdf4c
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git ca-certificates python3 \
        libxerces-c-dev libproj-dev zlib1g-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /opt/sumo
RUN git init -q . \
    && git remote add origin https://github.com/eclipse-sumo/sumo.git \
    && git fetch -q --depth 1 origin "${SUMO_COMMIT}" \
    && git checkout -q FETCH_HEAD

# Only the simulator and libsumo are needed: no GUI, netedit, language bindings, or FMI.
RUN cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
        -DCHECK_OPTIONAL_LIBS=ON -DENABLE_PROJ=ON \
        -DENABLE_FOX=OFF -DENABLE_NETEDIT=OFF -DENABLE_OSG=OFF -DENABLE_GDAL=OFF \
        -DENABLE_PYTHON_BINDINGS=OFF -DENABLE_JAVA_BINDINGS=OFF -DENABLE_CS_BINDINGS=OFF \
        -DENABLE_FMI=OFF -DENABLE_GTEST=OFF -DENABLE_PARQUET=OFF -DENABLE_JUPEDSIM=OFF \
        -DENABLE_FFMPEG=OFF -DENABLE_GL2PS=OFF \
    && cmake --build build --target sumo libsumocpp -j"$(nproc)" \
    && rm -rf build .git tests docs

# ---------------------------------------------------------------------------- tectonic
# Compiles the Figs. 11-12 PDFs. The warm-up build caches the TeX bundle files the figures
# need, so they compile without network access at run time.
FROM ubuntu:24.04 AS tectonic

ARG TECTONIC_VERSION=0.17.0
ARG TARGETARCH
ENV DEBIAN_FRONTEND=noninteractive \
    TECTONIC_CACHE_DIR=/opt/tectonic-cache

RUN apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && rm -rf /var/lib/apt/lists/*

RUN case "${TARGETARCH:-amd64}" in \
        amd64) arch=x86_64 ;; \
        arm64) arch=aarch64 ;; \
        *) echo "unsupported architecture: ${TARGETARCH}" >&2; exit 1 ;; \
    esac \
    && curl -fsSL "https://github.com/tectonic-typesetting/tectonic/releases/download/tectonic%40${TECTONIC_VERSION}/tectonic-${TECTONIC_VERSION}-${arch}-unknown-linux-musl.tar.gz" \
        | tar -xz -C /usr/local/bin tectonic

COPY docker/tectonic-warmup.tex /tmp/warmup/
RUN cd /tmp/warmup && tectonic --chatter minimal tectonic-warmup.tex && rm -rf /tmp/warmup

# ---------------------------------------------------------------------------- RECAST
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive \
    SUMO_HOME=/opt/sumo \
    PATH=/opt/sumo/bin:$PATH \
    TECTONIC_CACHE_DIR=/opt/tectonic-cache \
    RECAST_DOCKER=1

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake python3 \
        libxerces-c-dev libproj-dev zlib1g-dev \
        libeigen3-dev libssl-dev catch2 \
    && rm -rf /var/lib/apt/lists/*

COPY --from=sumo /opt/sumo /opt/sumo
COPY --from=tectonic /usr/local/bin/tectonic /usr/local/bin/tectonic
COPY --from=tectonic /opt/tectonic-cache /opt/tectonic-cache

WORKDIR /recast
COPY . .

RUN cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build-release -j"$(nproc)" \
    && cd build-release && ctest --output-on-failure

CMD ["bash"]
