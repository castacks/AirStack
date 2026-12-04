# M11-SIL-T39 two-GPU allocation and Isaac process affinity

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP05 and WP06 ·
predecessor `1411155f4` · branch `ore-ms-orb-development` · read-only diagnostics.

**CONFIGURATION CHANGE REQUIRED.** The existing livestream renderer is using
both GPUs visible to the workspace. A safe one-plus-one split cannot be
established in the running configuration. T38 remains blocked.
[Research mandate](../../RESEARCH_ROADMAP_MANDATE.md) · [T38 disposition](README.md)

| Workspace index and PCI bus | GPU UUID | Kit index and renderer assignment | PID 2270 memory | GPU utilization, 12 samples |
|---|---|---|---:|---:|
| 0 · `00:07.0` | `GPU-ac1e0f30-a545-f937-d2f4-d3d85e2adc5e` | 2 · `Replicator_01` | 3,149 MiB | 6–9% |
| 1 · `00:08.0` | `GPU-c41e62b8-ccc4-78b5-e7df-a3ea551a7157` | 3 · `Replicator_02` | 2,893 MiB | 6–8% |

The running PID's startup log shows Vulkan and CUDA initialized four devices;
the UUID prefixes map two of those Kit devices to the workspace GPUs above.
Kit's RTX multi-GPU manager first split the viewport, then assigned the
viewport and three Replicator render views across devices 0–3. One direct NVML
sample per GPU attributed 7% streaming-multiprocessor activity to PID 2270 on
each. The device-level series measured 6–9% activity overall with no encoder
sessions, and both display outputs were inactive during sampling. The
`nvidia-smi pmon` interface emitted no rows in this workspace. The NVML and Kit
observations establish actual use beyond retained memory. They do not measure
peak demand or establish that this workload depends on multiple GPUs to meet
its operational requirements. An earlier scoped Isaac RGB/depth run exercised
one GPU successfully. [Prior one-GPU evidence](../../isaac-readiness/GPU_FEASIBILITY.md)

The livestream service inherits a privileged Compose configuration. Docker
reports `Count=1` with no `DeviceIDs`, and the container configuration reports
`NVIDIA_VISIBLE_DEVICES=all`. PID 2270's environment reports
`NVIDIA_VISIBLE_DEVICES=void`, with `CUDA_VISIBLE_DEVICES` unset. The process
already has open GPU device handles, including workspace device minors 2 and 3.
The effective device access and Kit log establish that the Docker count and
process environment did not restrict the running instance to one device.
Pegasus leaves GPU selection to Isaac 5.1 defaults, including
`multi_gpu=True` and no `max_gpu_count` cap.
[Compose service](../../../../simulation/isaac-sim/docker/docker-compose.yaml) ·
[Pegasus launcher](../../../../simulation/isaac-sim/launch_scripts/pegasus_app.py) ·
[Isaac Sim 5.1 launcher API](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.simulation_app/docs/index.html)

The checked-in OSMO workflow requests `resources.default.gpu: 1`. This is the
template default. The running workspace is in a Kubernetes pod in
`osmo-workflows`, but a read-only current-pod request returned HTTP 403 and
there was no readable kubelet pod-resource device roster. The submitted GPU
request, scheduler-assigned UUIDs and per-UUID exclusivity could not be verified.
The two visible devices, their default compute mode, and the broader inner
container enumeration provide no scheduler entitlement.
[OSMO workflow template](../../../../osmo/workflows/airstack-dev.yaml) ·
[AirStack GPU assignment documentation](../../../../docs/simulation/isaac_sim/docker.md)

## Required allocation decision

- **Keep this livestream running.** Obtain a separate, scheduler-approved
  one-GPU OSMO worker with an explicit UUID outside this service's effective
  device set. Verify isolation and noninterference, then use that UUID for the
  sealed T37 stopped preflight under the T38 authorization. The currently visible
  pair supplies no safe candidate for this path.
- **Split the same two GPUs in a future session.** Obtain the scheduler's
  two-UUID allocation record and separate approval to recreate the livestream
  with one UUID. Replace Compose `count` with a single `device_ids` entry and
  set `NVIDIA_VISIBLE_DEVICES` to the same UUID. Enforce the boundary with a
  non-privileged GPU container or an outer scheduler device boundary verified
  to hold with the inner Docker service. The existing isolated writer override
  demonstrates the UUID settings. Isaac's `multi_gpu=False` and
  `max_gpu_count=1` can limit rendering in the next launch. Container device
  isolation still needs verification. Confirm the livestream and sensor paths
  on that GPU, then reserve the other UUID for T38 and complete the sealed
  stopped preflight. The sealed T37 launcher already accepts an explicit UUID.
  [Writer override](../../../../overrides/ore-ms-m11-writer.compose.yaml) ·
  [Docker Compose GPU support](https://docs.docker.com/compose/how-tos/gpu-support/) ·
  [NVIDIA container GPU enumeration](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/docker-specialized.html) ·
  [T37 procedure](../palm-replay-adapter/README.md)

No worker was created or launched. The services, visibility and scheduler
allocations were left as found, and the before/after service snapshots matched.
Local evidence is in `/root/ore-ms-artifacts/t39/diagnosis/`. The verified
nine-entry manifest SHA-256 is
`5425da78ff03a797f8cb1477c703cb48b6f22303c957a19b705508dd8e0ead7e`.
T34 **HOLD**, T35 closure, M11-R1 conditional acceptance, V09/V11
**INCONCLUSIVE**, R4 cadence **FAIL** and INT-17 **OPEN/HOLD** are unchanged.
