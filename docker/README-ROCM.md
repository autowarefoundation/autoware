# ROCm / AMD GPU support (experimental)

This document describes the opt-in ROCm image layer for AMD GPUs. It mirrors
the structure of the CUDA image path but deliberately has a **narrower scope**.

## What is supported

- ROCm runtime + HIP toolchain installation (`rocm-hip-runtime`, `rocBLAS`,
  `rocFFT`, `hipBLAS`, `rocminfo`).
- `base-rocm-runtime` / `base-rocm-devel` images built on top of `base`.
- GPU visibility verification in the `base-rocm-runtime` image via `rocminfo`
  (see "Verify GPU access" below).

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

Planning simulation uses the default compose file — no extra overlay:

```bash
xhost +local:docker
cd docker/examples/demos/planning-simulator
HOST_UID=$(id -u) HOST_GID=$(id -g) \
  docker compose -f docker-compose.yaml run --rm planning-simulator
```

For hardware-accelerated RViz rendering on AMD GPUs, follow the
[existing AMD rendering instructions](https://github.com/autowarefoundation/autoware/blob/5ceb67ff49a5252c760cd9c51851e7e034e59f7c/docker/examples/demos/planning-simulator/README.md#L26-L37),
which pass the host device group IDs. Note that the stock amd64 Universe image
contains no `render` group by name (`getent group render` returns 2), so group
mappings there use numeric host GIDs rather than `group_add: [render]`.

## Verify GPU access (ROCm runtime image)

The runtime image carries its own GPU test, run from the **host** against the
runtime tag built in [Build](#build) (the standalone ROCm base images lack the
compiled Universe workspace needed for the demo, and the GHCR `base-rocm-*`
tags are not published until the images land in CI). `set -o pipefail` makes
the pipeline fail when `rocminfo` itself fails — a plain pipe would return the
status of the last command and mask errors. `grep` consumes the whole stream
rather than using `-q`, so `tee` is not killed by SIGPIPE (which would make
`pipefail` return 141 even when a GPU agent is present):

```bash
docker run --rm --device /dev/kfd --device /dev/dri \
  autoware:base-rocm-runtime-jazzy \
  bash -o pipefail -c 'rocminfo 2>&1 | tee /tmp/rocminfo.out | grep -E "Device Type:[[:space:]]*GPU"'
```

The command exits non-zero unless both conditions hold: `rocminfo` exits 0 and
the output contains a GPU agent line. The full output is preserved at
`/tmp/rocminfo.out` inside the container for inspection.

> **Note — GPU detection is not rocBLAS support.** `rocminfo` only proves the
> device is visible. In the Jazzy runtime, `rocblas 4.4.0.60400-47~24.04` ships
> neither `gfx1151` Tensile files nor the generic `TensileLibrary.dat` that the
> ROCm 6.4 loader loads, so a passing detection does not guarantee rocBLAS
> kernels can run on a Radeon 8060S (gfx1151).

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
