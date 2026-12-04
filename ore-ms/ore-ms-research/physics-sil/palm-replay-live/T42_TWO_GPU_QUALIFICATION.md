# M11-SIL-T42 two-GPU OSMO qualification

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP05 and WP06 ·
predecessor `3ca61f164` · branch `ore-ms-orb-development`.

**BLOCKED — SPECIFIC EXECUTION PREREQUISITE**

T42 stopped at Step 2. The running Isaac livestream container could open the
PALM replay worker's GPU device. This failed the required isolation check before
the sealed T38 stopped preflight or any live replay startup.
[T40 predecessor](T40_OSMO_WORKFLOW_QUALIFICATION.md) ·
[Sealed T38 experiment](README.md) ·
[T37 adapter and launcher](../palm-replay-adapter/README.md)

| Check | Observed evidence |
|---|---|
| Workflow identity and submitted spec | The latest AirStack dev workflow was `airstack-dev-343` (`1c3a8d0c72624d2fa2bb78c17b52cf2c`), submitted at 22:03:02 UTC after OSMO recorded `airstack-dev-342` as canceled. The submitted spec assigned `workspace` to `workspace-gpu` and `palm-replay-worker` to `palm-replay-gpu`, each with `gpu: 1`. |
| Task roster and access | OSMO reported both tasks **RUNNING** in distinct pods on the same Kubernetes node. The workspace hostname matched the scheduled workspace task UUID `de5d211d86c64417a540136bc6087baa`. An interactive, read-only OSMO exec reached the replay worker and returned its scheduled task UUID `01e26cc79db4429e86b4f4386625bea2`. |
| Effective task devices | The workspace reported only `GPU-2fe37a0b-749f-77ec-b3a5-66454f4e41c6`. The replay worker reported only `GPU-c90e144e-c44a-15ca-ec22-f13f91d607e6` at PCI address `00000000:00:08.0`, with `/dev/nvidia3` (major 195, minor 3). A worker-side query of the workspace UUID returned “No devices were found” with exit status 6. The OSMO roster reported pod and node bindings without a GPU UUID field. |
| Livestream access to worker device | Docker reported `isaac-sim-livestream` as privileged with an NVIDIA device request of count 1. Inside it, NVML enumerated four GPUs. A query of the worker GPU UUID returned the same PCI address with exit status 0. A direct `open(O_RDWR)` of `/dev/nvidia3` succeeded and the process closed the descriptor immediately. |
| Operational stack | The existing livestream Kit process, PID 4113, held 2,628 MiB on the workspace GPU before and after the check. The livestream, robot desktop and GCS remained running. The service snapshots matched byte for byte across container IDs, images, start times, restart counts and statuses. Snapshot SHA-256: `68666a80ca5176c328a23bbe4000f95f21a2b824ca0ffb6924f518cd86b0f4ec`. |

Step 1 passed. OSMO events recorded the worker pulling the pinned Isaac image
digest, and all 11 frozen T37 inputs passed hash verification in the workspace. Step 3
worker-environment qualification was not reached. Zero replay containers, Kit
startups and update brackets were attempted. Live Kit logs, stage witnesses,
consumer receipts, control outcomes and an independent live audit were therefore
not produced.

The prerequisite for a later attempt is a worker GPU whose device access is
denied inside the operational Isaac livestream container. This qualification
provides no live PALM field-transport result. T34 remains **HOLD**, the T35
forecast route remains closed, M11-R1 retains conditional acceptance,
V09/V11 remain **INCONCLUSIVE**, R4 cadence remains **FAIL**, and INT-17
remains **OPEN/HOLD**. [M11 scientific status](../../M11_SCIENTIFIC_STATUS.md)

The submitted spec, task records, device observations, input hash verification
and service snapshots are retained outside Git at
`/root/ore-ms-artifacts/t42/workflow-qualification/`. All 28 entries in
`SHA256SUMS` verified. The manifest SHA-256 is
`6eeba5cd61f5685688f7e4071dd70426987110672c2679462e23e694ca04bceb`.
