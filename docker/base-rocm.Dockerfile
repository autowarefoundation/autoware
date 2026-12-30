# check=skip=InvalidDefaultArgInFrom
# ROCm base image for AMD GPUs. Mirrors base-cuda.Dockerfile.
#
# IMPORTANT scope note:
#   This image provides the ROCm runtime + HIP toolchain only. It intentionally
#   does NOT bundle TensorRT / spconv / autoware_cuda, because those are
#   NVIDIA CUDA kernels with no drop-in ROCm replacement. Workloads that need
#   GPU perception (LiDAR/camera detection, traffic-light classification) are
#   therefore NOT accelerated here. Planning simulation uses dummy perception
#   and runs fine on this image.
#   GPU visibility is verified from the host against the runtime tag with the
#   rocminfo test in docker/README-ROCM.md ("Verify GPU access"); that test
#   proves device visibility only, not rocBLAS kernel support.
ARG BASE_IMAGE

FROM ${BASE_IMAGE} AS base-rocm-runtime
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ARG ROS_DISTRO

USER ${USERNAME}
# hadolint ignore=DL3003
RUN --mount=type=bind,source=ansible-galaxy-requirements.yaml,target=/tmp/ansible/ansible-galaxy-requirements.yaml \
    --mount=type=bind,source=ansible,target=/tmp/ansible/ansible \
    --mount=type=cache,id=apt-cache-${ROS_DISTRO},target=/var/cache/apt,sharing=locked \
    --mount=type=cache,id=apt-lists-${ROS_DISTRO},target=/var/lib/apt/lists,sharing=locked \
    --mount=type=cache,id=pipx-cache,target=/home/aw/.cache/pipx,uid=1000,gid=1000 \
    pipx install --include-deps "ansible==10.*" && \
    cd /tmp/ansible && \
    ansible-galaxy collection install -f -r ansible-galaxy-requirements.yaml && \
    ansible-playbook autoware.dev_env.install_rocm \
      -e "rosdistro=${ROS_DISTRO}" && \
    pipx uninstall ansible
USER root

ENV PATH="/opt/rocm/bin${PATH:+:$PATH}"
ENV LD_LIBRARY_PATH="/opt/rocm/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

FROM base-rocm-runtime AS base-rocm-devel
ARG ROS_DISTRO

USER ${USERNAME}
# hadolint ignore=DL3003
RUN --mount=type=bind,source=ansible-galaxy-requirements.yaml,target=/tmp/ansible/ansible-galaxy-requirements.yaml \
    --mount=type=bind,source=ansible,target=/tmp/ansible/ansible \
    --mount=type=cache,id=apt-cache-${ROS_DISTRO},target=/var/cache/apt,sharing=locked \
    --mount=type=cache,id=apt-lists-${ROS_DISTRO},target=/var/lib/apt/lists,sharing=locked \
    --mount=type=cache,id=pipx-cache,target=/home/aw/.cache/pipx,uid=1000,gid=1000 \
    pipx install --include-deps "ansible==10.*" && \
    cd /tmp/ansible && \
    ansible-galaxy collection install -f -r ansible-galaxy-requirements.yaml && \
    ansible-playbook autoware.dev_env.install_rocm \
      -e "rosdistro=${ROS_DISTRO}" \
      -e rocm_devel=true && \
    pipx uninstall ansible
USER root
