# syntax=docker/dockerfile:1
#
# FAROL2 environment: ROS 2 Jazzy plus every dependency declared by the farol2
# packages. The source code is not copied in: the workspace is mounted when a
# container runs, so this image only needs rebuilding when a package.xml
# dependency changes (Dockerfile.dockerignore sends only the manifests).
#
# Build from the farol2 repository root:
#   docker build -f docker/Dockerfile -t farol2-env:jazzy .

ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base

ARG DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ccache keeps compiled objects between throwaway containers. rosbridge is for
# farol up --rosbridge (Polar); no package depends on it.
RUN apt-get update \
 && apt-get install -y --no-install-recommends ccache "ros-${ROS_DISTRO}-rosbridge-suite" \
 && rm -rf /var/lib/apt/lists/*

# Install what the package manifests declare. The build context (mounted, not
# copied) holds only package.xml files.
# Eigen3 is not a rosdep key: the same packages also declare 'eigen'.
RUN --mount=type=bind,target=/tmp/farol2 \
    apt-get update \
 && rosdep update --rosdistro "${ROS_DISTRO}" \
 && rosdep install --from-paths /tmp/farol2 --ignore-src --rosdistro "${ROS_DISTRO}" \
        --skip-keys "Eigen3" -y \
 && rm -rf /var/lib/apt/lists/*
