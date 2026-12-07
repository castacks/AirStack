# RRM-C001-F00 — M02-SIL-R94

## F00-SIL-EXP-001 paused Kit attempt

**2026-12-07 UTC · Kit startup PASS. Scene load FAIL. Overall experiment INCOMPLETE.** Resumed under PD-R94 from `0ec5b8e62`. Exactly one paused attempt ran. Stage C/D remained held.

The live local workspace matched the R93 pod, Docker daemon and PD-provided workflow UUID `1b9e448c51d846f9987876584934212d`. The workspace init process age was 77,240 seconds. Against the PD-confirmed 24-hour duration, this left an estimated 9,160 seconds at dispatch. PD retained the established website fallback. No fallback action was needed.

The previously stopped R93 object was started as a new process generation with `/bin/sleep 120`; no second object was created. The pinned Isaac image `sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf`, seven binds, NVIDIA device reservation and paused environment matched R93. The original USD, three textures, R79 bin and R91 probe passed their recorded hashes. After the idle isolation checkpoint, the exact R91 foreground command streamed the unmodified probe into the container with Play disabled. [Input identities](../../evidence/F00-SIL-M02-R94/inputs.json) · [R91 command](../F00-SIL-M02-R91/EXECUTION_PACKAGE.md#exact-commands-after-pd-release)

| Criterion | Result | Observation |
|---|---|---|
| Kit startup | **PASS** | Kit logged `app ready` at 28.029 s and `Simulation App Startup Complete` at 32.464 s on its elapsed clock. Vulkan selected the NVIDIA RTX PRO 5000 Blackwell with driver 580.126.20, and CUDA enumerated device 0. |
| Scene loading | **FAIL** | The launcher raised `RuntimeError: Could not find assets root folder` before opening the local scene. Pegasus imports `params.py`, which performs a synchronous NVIDIA asset-root lookup before the launcher selects the local USD. The lookup used the default remote Isaac 5.1 root in the isolated configuration. This was a startup dependency failure before USD load. |
| Material resolution | **INCOMPLETE** | The checked local textures were available. Runtime material and texture resolution did not occur before the import failure. |
| Paused state | **INCOMPLETE** | The timeline probe attached and recorded `playing=false` once. No PLAY event was logged. The initialized 10-second observation window did not begin. |
| Physics-time stability | **INCOMPLETE** | There were zero world samples. No physics time or step comparison was possible. |
| Effective isolation | **PASS for observed scope** | Rechecked GPU UUID, UID/GID 1234, all capability sets zero, no-new-privileges, approved mounts/device inventory and connected-only IPv4 route. The inspected internal bridge had only the test container. Repeated cgroup process observations found Kit and expected helper processes, with no PX4, MAVROS, robot graph or native guard observed. The asset lookup attempted to resolve a remote root and failed. No active egress test was run. |
| Scoped shutdown | **PASS for this termination** | The Kit Python process was already absent before the scoped Docker stop. Its foreground wrapper ultimately returned 0 even though the log contained a Python exception. SIGTERM stopped the remaining init/sleep generation. Docker reported exit 143 and PID zero. Both bound pidfds reported exit and the recursive cgroup reported `populated 0`. No running or replacement container remained. |

[Kit foreground log](../../evidence/F00-SIL-M02-R94/kit-foreground.log) · [Process observations](../../evidence/F00-SIL-M02-R94/process-observations.jsonl)

## Timing and evidence

- Kit dispatch was `17:02:00.894243 UTC`. The asset-root failure was logged at approximately 79.675 s on the Kit clock. The observer recorded foreground completion 83.141 s after dispatch.
- Docker stop request was `17:03:24.035881 UTC`. Docker recorded container exit at `17:03:24.088419622 UTC`. Positive process and recursive cgroup absence followed at `17:03:24.097782 UTC`, **61.9 ms** after the stop request on the observer clock. This is a scoped stop after Kit failure and supplies no loaded Kit shutdown bound. The stopped object remains for review.
- The target container log captured NVIDIA `driverInitFileInfo` / `init` result 11 near teardown, as in R93. Vulkan and CUDA initialization succeeded during Kit startup. The diagnostic cause remains unresolved.
- Raw output is in `/osmo/data/output/rrm-r94-kit.sgbq3lll`. The repository contains the foreground log, isolation and process evidence, shutdown receipts and checksums. OSMO website log export was unavailable inside the local workspace. The local Docker log includes both R93 and R94 timestamps.

[Stop receipts](../../evidence/F00-SIL-M02-R94/stop-result.json) · [Final Docker state](../../evidence/F00-SIL-M02-R94/stopped-state.json) · [SHA-256 manifest](../../evidence/F00-SIL-M02-R94/SHA256SUMS)

**Next decision.** Keep integrated validation held. For a separately authorized paused repeat, verify a local Isaac asset root and apply the existing asset-root setting before Pegasus imports, preserving the original USD, verified textures and internal bridge. Confirm the approach supplies all import-time and scene dependencies before release. Do not retry the unchanged launcher or widen network isolation to work around the import. Kit/GPU startup and scoped cleanup are new M02 environment evidence. They do not close any frozen F00 row, including AUT-16, AUT-17 or physical SAFE-03. [Pegasus import-time lookup](../../../simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/params.py#L41) · [Existing pre-import asset-root setting](../../../simulation/isaac-sim/launch_scripts/example_multi_drone_scene_import.py#L24) · [F00 reconciliation](../../verification/matrices/M00_REQUIREMENTS_RECONCILIATION.csv)
