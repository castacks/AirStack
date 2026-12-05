# RRM-C001-F00 — M02-SIL-R70 development candidate preflight

2026-12-05 UTC. Starting checkout clean `ore_proj` at `2ff8b9c407715d6350e0ebe553e20efd49b66930`.

- The installed `airstack` resolves to `/root/AirStack/airstack.sh`. Native daemon architecture was x86_64 with 48 reported CPUs, 232195321856 bytes reported memory and 4.1 TiB free on the filesystem containing `/osmo/run/docker`. The default docker driver reported running BuildKit v0.33.1 and Linux/amd64 support. There were zero containers and images at entry. PID 1 had `OSMO_AIRSTACK_UP=false`.
- Static Compose rendering selected only `robot-desktop`, with no service dependencies, context `robot/docker`, `Dockerfile.robot`, `ROS_DISTRO=jazzy` and `BASE_IMAGE=nvidia/cuda:13.0.2-base-ubuntu24.04`. The output tags are `airlab-docker.andrew.cmu.edu/airstack/airstack:v0.20.8_robot-x86-64_dev` and `airlab-docker.andrew.cmu.edu/airstack/airstack:cache_robot-x86-64_dev`, local unless explicitly pushed. The R69 override is absent.
- The CUDA tag exposed amd64 manifest `sha256:605fb0c8acf8674e164d822da8a8521f3a655056e569f0899e72ae940e1fe7dc`. The build log records actual index `sha256:2ab6381d970b211fb93853796dc6707eb8a72575a375c422b17cf4d8b2641701` and config `sha256:c04d5b77a27ff92cdd123bb52bf4b4a5fb4ce7a3d4279c1c5acca425967b2766`. This is an observation of tag resolution for this attempt.
- Exact command from `/root/AirStack`:

  ```bash
  timeout --signal=TERM --kill-after=15s 25m env -u AIRSTACK_REGISTRY_CACHE -u AIRSTACK_REGISTRY_CACHE_PUSH BUILDKIT_PROGRESS=plain ./airstack.sh images build robot-desktop
  ```

- Offline checks independent of the build: all eight sealed M04A source hashes passed. Compose rendered `AUTOLAUNCH=false`, `AIRSTACK_STACK_ENTRY=f00_m04b`, and read-only mounts at `/root/AirStack/stacks` and `/rrm-m04a/install`, both with automatic source path creation disabled. This did not mount or install the overlay. Native source retains the default 10-second startup deadline and 250 ms service and response bounds.
