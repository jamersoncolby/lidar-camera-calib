# ==========================================
# Stage 1: Development & Build Environment
# ==========================================
# Same base and toolchain as ekf-fusion-engine, so ekf_core builds identically.
FROM ubuntu:22.04 AS dev

ENV DEBIAN_FRONTEND=noninteractive

# C++17 build tools, linters, and maths/test libraries.
# OpenCV / PCL are NOT installed yet: W3 (deskew, plane fit) needs only Eigen.
# Add them here when a week actually needs them (slower first build).
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    ninja-build \
    git \
    gdb \
    clang-format \
    clang-tidy \
    clangd \
    libeigen3-dev \
    libgtest-dev \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Non-root user matching standard Linux UID/GID (avoids host file permission locks).
# /workspace is pre-created and owned by devuser (WORKDIR alone would make it root-owned).
ARG USERNAME=devuser
ARG USER_UID=1000
ARG USER_GID=$USER_UID
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME -s /bin/bash \
    && mkdir -p /workspace && chown $USERNAME:$USERNAME /workspace

USER $USERNAME
WORKDIR /workspace

# Builder and runtime stages are added once this repo has an executable
# (the KITTI CLI, W3-D3 onward). Pattern to copy from ekf-fusion-engine:
#   FROM dev AS builder      -> COPY sources, cmake Release build
#   FROM ubuntu:22.04 AS runtime -> copy only the binary
