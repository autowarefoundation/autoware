# ROCm / AMD GPU support (experimental)

This document describes the opt-in ROCm image layer for AMD GPUs. It mirrors
the structure of the CUDA image path but deliberately has a **narrower scope**.

## What is supported

- ROCm runtime + HIP toolchain installation (`rocm-hip-runtime`, `rocBLAS`,
  `rocFFT`, `hipBLAS`, `rocminfo`).
- `base-rocm-runtime` / `base-rocm-devel` images built on top of `base`.
- Hardware-accelerated `rviz` rendering on AMD GPUs via Mesa `radeonsi`, using
  the `docker-compose.rocm.yaml` overlay (passes `/dev/kfd` and `/dev/dri`).
- Planning simulation (dummy perception, real planning/control) on AMD hosts.

## What is NOT supported

Autoware's GPU **perception** stack is CUDA-specific and has no drop-in ROCm
replacement. The following remain unavailable on the ROCm path:

| Component                          | Why not portable                                                                    |
| ---------------------------------- | ----------------------------------------------------------------------------------- |
| TensorRT                           | NVIDIA proprietary inference runtime; ROCm uses MIGraphX/HIP with incompatible APIs |
| spconv                             | Ships prebuilt CUDA (`cu130`) `.deb` packages only                                  |
| `autoware_cuda`, `cuda_blackboard` | CUDA kernels; require a HIP port                                                    |

Consequently these features still need an NVIDIA GPU:

- LiDAR-based object detection
- Camera-based object detection
- Traffic light detection / classification

If you only need planning simulation, no GPU is required at all — use the
CPU image (`universe-jazzy`) and the default software-rendering compose file.

## Build

```bash
docker buildx bake -f docker/docker-bake.hcl rocm
```

Pass `ROS_DISTRO=humble` to build for ROS 2 Humble. The ROCm version is
selected per Ubuntu release in `ansible/roles/rocm/defaults/main.yaml`. When
running the Ansible role directly (not via `docker buildx bake`), override it
with `-e rocm_version=6.4` if AMD publishes a newer repo for your release;
`docker buildx bake` does not accept `-e`.

## Run

```bash
xhost +local:docker
cd docker/examples/demos/planning-simulator
HOST_UID=$(id -u) HOST_GID=$(id -g) \
  docker compose -f docker-compose.yaml -f docker-compose.rocm.yaml \
  run --rm planning-simulator
```

Verify the GPU is visible inside the container (the ROCm base images alone do
not include the compiled Universe workspace needed for the demo, so run this in
the runtime image):

```bash
rocminfo | grep -iE 'Agent|Device Type' | head
```

A GPU is usable only when `rocminfo` exits 0 and reports a GPU device type;
`rocminfo` can print messages even when no GPU is present. For hardware-accelerated
RViz rendering on AMD GPUs, see the [existing AMD rendering instructions](https://github.com/autowarefoundation/autoware/blob/5ceb67ff49a5252c760cd9c51851e7e034e59f7c/docker/examples/demos/planning-simulator/README.md#L26-L37).
The `docker-compose.rocm.yaml` overlay already passes `/dev/kfd`, `/dev/dri`, and
the `video`/`render` groups, so no second `seccomp=unconfined` overlay is needed.

## Known limitations

- ROCm apt repositories are hosted at `repo.radeon.com`; hosts behind a proxy
  that blocks this domain cannot build the ROCm images. This is an environment
  constraint, not an Autoware bug.
- The container needs `/dev/kfd` and `/dev/dri/renderD*` on the host. If the
  host kernel loads `amdgpu` but does not expose these nodes, ROCm cannot see
  the GPU; check `ls -l /dev/kfd /dev/dri` before filing an issue.
- The Ansible role does not install host drivers because container images must
  not install them. Install host drivers separately on the host via AMD's
  `amdgpu-install` package.
