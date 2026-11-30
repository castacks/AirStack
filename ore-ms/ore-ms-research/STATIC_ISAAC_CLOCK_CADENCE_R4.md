# Static Isaac R4 clock cadence preflight

```yaml
milestone: M11
phase: IV
iteration: R4
task_ids: [INT-17]
starting_commit: 23da5f9f64c462156f2964030deaab4116fcb61c
result: INCONCLUSIVE
```

30 November 2026 UTC. The resume check reached the same workspace hostname, `22d9bef5897a454c-55de3a8a733b4df1`, and Docker's default context. Inspection of the pinned digest again returned `No such image`. The host GPU was visible, `/tmp` was writable, and the timeout utility was present. The submitted workflow's task environment could not be verified from this session. The image prerequisite stopped this attempt before worker changes, CPU execution, or a live launch. Mount, ROS discovery and shutdown configuration for the submitted task remain unverified. [Current readiness result](static-isaac-geometry-r4/clock-cadence-qualification.json)

## Prior preflight

30 November 2026 UTC. Preflight stopped because the pinned Isaac image was absent from the workspace Docker cache. Local inspection of the exact digest returned `No such image` and the image list was empty. There were zero diagnostic launches and zero measured epochs. No scientific gate was evaluated on a new live sequence. The prior machine-readable record is retained in Git at the resume starting commit.

## Preflight and independent review

| Check | Observation |
| --- | --- |
| Scope | M11 Phase IV, `INT-17` independent simulator verification receipts. The requested clock-only check follows the R4 integration handoff. The mandate separately gates pilot activity. |
| Runtime | The default Docker context and daemon responded. The host could query the NVIDIA GPU. The Isaac image could not be inspected by digest, so its config ID and in-container GPU availability could not be verified. |
| Inputs and archival evidence | The checkout's explicit-clock worker and the pinned stage matched their historical SHA-256 digests. The four prior R4 raw archive paths were absent locally. Historical assertions below use the checked-in summary. |
| Isolation | The daemon had no operational or stopped containers before or after the read-only inspection. The prior isolation contract specified exactly two scratch binds with read-only input and writable output, no network, private IPC, no privilege, ROS domain 91 and localhost discovery. A stopped-container inspection and ROS checks require the pinned image. |
| Storage and shutdown | A local scratch write/read succeeded and the host timeout utility was present. The earlier diagnostic had a 180-second host deadline with a 15-second kill grace. Current acquisition seals, shutdown journal and exit inspection have no run to review. |
| CPU and integrity | All 104 relevant CPU tests passed, including the explicit-step and frozen receipt suites. Frozen M05–M08 package and plan checksums passed. |

[Roadmap mandate](RESEARCH_ROADMAP_MANDATE.md) · [Task catalog](14_WORK_BREAKDOWN_STRUCTURE.csv) · [Explicit-step protocol](STATIC_ISAAC_EXPLICIT_CLOCK_R4.md) · [Offline association and timing gates](STATIC_ISAAC_CLOCK_GEOMETRY_INTEGRATION_R4.md) · [Structured mount validator](STATIC_ISAAC_MOUNT_VALIDATION_R3.md)

From the checked-in explicit-clock summary, the independently recomputed bridge truncation maps the two recorded native monotonic times to `400000005` and `500000007` ns. Its listed wire stamps agree with those values. The difference is `100000002` ns, two nanoseconds above the required cadence. The reported native times and bridge conversion account for that difference. Those historical brackets predate the fixed tick 10–30 measurement population. The raw journals and shutdown files could not be independently rechecked here. [Historical live summary](static-isaac-geometry-r4/explicit-clock-live-verification.json)

## Pending qualification

The pinned image must be available in an authorized isolated workspace before stopped-container, mount and discovery checks can proceed. Use the existing play/commit, one-step, zero-delta render and raw callback protocol. The existing worker covers two brackets. A future cadence worker must extend it to retain warm-up and fixed ticks 10–30, enforce each exact `100_000_000` ns interval as soon as the second epoch is accepted, and require an exact `2_000_000_000` ns endpoint difference. A host deadline must cover setup, the declared bound per bracket and shutdown. Preserve the first rejected bracket and all preceding evidence. Have an independent reviewer join the native events, boundary snapshots and wire stamps and verify the acquisition hashes and host exit. [Frozen fixture](static-isaac-receipt/fixture.json) · [Worker](static-isaac-geometry-r4/explicit_clock_r4.py)
