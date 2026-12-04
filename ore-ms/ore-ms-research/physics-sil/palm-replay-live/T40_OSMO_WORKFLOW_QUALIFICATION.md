# M11-SIL-T40 OSMO workflow qualification

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP05 and WP06 ·
predecessor `231cf4c78` · branch `ore-ms-orb-development`.

**BLOCKED — EXECUTION PREREQUISITE.** The workflow identification and
allocation gate stopped T40. The active OSMO workflow has one declared and
running task, `workspace`. There is no PALM replay task to receive a GPU
allocation or provide the T38 execution environment.
[Research mandate](../../RESEARCH_ROADMAP_MANDATE.md) ·
[T39 allocation decision](T39_GPU_ALLOCATION.md) · [Sealed procedure](../palm-replay-adapter/README.md)

| Qualification item | Observed evidence |
|---|---|
| Active workflow and task | OSMO identified `airstack-dev-342` (`3afa419bfda94a3ebb07a02ab6d245d6`) as **RUNNING**. Its verbose task roster listed only group `airstack`, task `workspace`, pod `3afa419bfda94a3e-45526184818d4a5d`. The pod name matched the local Kubernetes service-account binding. |
| Submitted task specification | `osmo workflow spec` listed one privileged task, `workspace`, using `workspace-gpu` with `gpu: 1`. The spec also declared a `palm-replay-gpu` resource with `gpu: 1`. No task referenced it. |
| Scheduler allocation access | The OSMO task record reported the pod and node, with no allocated GPU UUID field. Kubernetes denied both current-pod GET and pod LIST with HTTP 403. The kubelet pod-resource directory was absent in the workspace. A distinct scheduler-approved worker GPU and worker access could not be established. |
| Effective workspace GPU observation | NVIDIA inventory reported one visible GPU, `GPU-d239ce7e-f4bf-d17c-8e77-66cf1d6a680a`, on driver `580.126.20`. Docker process inventory associated GPU-active PID `2217` with `isaac-sim-livestream`. Its reported GPU memory was 3,149 MiB. This is scoped evidence of current one-GPU use. Scheduler entitlement, isolation from a worker GPU, and one-GPU sensor-path performance remain unqualified. |
| Operational snapshot | `isaac-sim-livestream`, `airstack-robot-desktop-1` and `airstack-gcs-1` were running. Before and after snapshots matched byte for byte, including container IDs, images, start times and restart counts. The snapshot SHA-256 was `6bbb51d94924b786bcf3bf2aecf28223f94abfa76db40f45f6294f440ee17c3b`. |

T40 stopped at Step 1. GPU isolation and the one-GPU sensor-path qualification
remain untested. No stopped worker preflight ran, no worker container was
created, and no Kit startup or update bracket was attempted. The next entry
condition is an actual PALM replay task with an accessible environment and a
scheduler record identifying the distinct per-task GPU allocations. Only then
can T40's isolation and operational checks precede the sealed T38 procedure.

Original OSMO responses, Kubernetes access results, Docker and NVIDIA
observations, and both service snapshots are retained locally under
`/root/ore-ms-artifacts/t40/workflow-qualification/`. All 14 entries in
`SHA256SUMS` verified. The manifest SHA-256 is
`b7f102ee74837112e0598f34a34d555cda20037c0c68918ab0831917725adb55`.

T34 remains **HOLD** and the T35 forecast route remains closed. M11-R1 retains
conditional acceptance, V09/V11 remain **INCONCLUSIVE**, R4 cadence remains
**FAIL**, and INT-17 remains **OPEN/HOLD**.
[M11 scientific status](../../M11_SCIENTIFIC_STATUS.md)
