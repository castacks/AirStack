# RRM-C001-F00 — M02-SIL-R101

## F00-SIL-EXP-002 extended orderly-close trial

**2026-12-07 UTC · FAIL — Kit crashed during application shutdown. Final scoped containment PASS.** Predecessor R100 at `3dcb31718`. One trial ran under PD-R101-RELEASE. No further trial was scheduled.

The pinned Isaac 5.1 image, original scene and texture hashes, R96 local-root manifest, R100 executable-identity observer, R98 close hook and approved Compose fingerprint matched. All 22 existing observer/containment fixtures passed. The live workflow matched the R93 workspace. Its PD-confirmed 24-hour allocation less workspace age left approximately 1,145 s before launch. The scoped Docker path was available and the PD retained the website contingency. The observer set a 60 s monotonic deadline from close request. It required the request within 45 s of the finite 120 s idle wrapper's startup to reserve at least 15 s after the absolute cutoff for containment. No isolation or shutdown workaround was introduced. [Offline checks](../../evidence/F00-SIL-M02-R101/offline-checks.txt) · [Exact inputs](../../evidence/F00-SIL-M02-R101/inputs.json)

| Criterion | Result |
|---|---|
| Paused Kit, scene and materials | **PASS.** Startup completed in 8.961 s. Kit resolved the original Grid scene, three local textures and OmniPBR. Eleven positive stopped samples spanned 10.011 s with physics time and step zero and no Play. |
| Close request and acknowledgment | **PASS.** The hook acknowledged close after 54.419 ms and the foreground logged `Simulation App Shutting Down`. Fast shutdown was disabled. |
| Completed shutdown without fatal errors and foreground exit 0 | **FAIL.** Shutdown progressed through 331 extension entries. The last was `omni.kit.async_engine-0.0.3` at Kit elapsed 60.688 s, approximately 39.4 s into shutdown on the Kit log clock. Python then reported a segmentation fault during garbage collection in `omni/kit/ui/editor_menu.py:29`, in `__del__`. The shell reported a Python segmentation fault and the Kit foreground wrapper returned **1**. This happened before the 60 s close deadline and before any Docker stop signal. |
| Kit absence before idle stop | **PASS.** Both the bound Kit Python and exec wrapper pidfds signaled exit. Only init and sleep remained in the recursive cgroup before stop. |
| Idle stop and final absence | **PASS.** The full-ID stop was used after the failed Kit exit to stop the idle wrapper. Final container status was exited 143 with PID zero, both remaining pidfds exited, and the recursive cgroup reported `populated 0`. No running container remained. No fallback signal was needed against a live Kit process. |
| Effective isolation | **PASS for observed scope.** The approved GPU, UID/GID, capabilities, internal route, devices and binds matched. The empty vehicle/sensor scope and process observations showed no excluded workload. Stage C/D stayed held. |

[Kit log](../../evidence/F00-SIL-M02-R101/kit-foreground.log) · [Scene and pause samples](../../evidence/F00-SIL-M02-R101/pause-and-scene.jsonl) · [Materials](../../evidence/F00-SIL-M02-R101/material-resolution.json) · [Kit absence before stop](../../evidence/F00-SIL-M02-R101/kit-absence-before-container-stop.json)

### Close timeline

| UTC | Event |
|---|---|
| 19:15:57.585024 | Application-close request recorded. |
| 19:15:57.639443 | Close acknowledgment, UTC derived from the request clock and Kit monotonic timestamp. Observer collected it at 19:15:57.730014. |
| 19:16:46.404606 | Docker exec-die event reported foreground status 1. |
| 19:16:46.437545 | Kit and wrapper absence verified, **48.853 s** after request and within the 60 s window. |
| 19:16:46.438150 | Scoped Docker stop requested for the remaining idle container. |
| 19:16:46.496240392 | Docker state recorded container exit 143. |
| 19:16:46.499666 | Final bound-process and cgroup absence positively verified, **61.530 ms** after the idle stop request. |

The USD reference count of 2 warning recurred while the context was closing the anonymous World stage. The later garbage-collection destructor failure is a separate observed event. The log and Python stack do not establish a causal relationship or identify a native root cause. The measured times establish neither a successful orderly-close duration nor an operational stop bound. [Docker events](../../evidence/F00-SIL-M02-R101/docker-events.txt) · [Stop receipts](../../evidence/F00-SIL-M02-R101/stop-result.json)

Raw evidence including the native Kit log is in `/osmo/data/output/rrm-r101-kit.4t6ecyzx`. Local Docker logs and events were retained. Authenticated OSMO task logs were unavailable in the workspace. [Committed checksums](../../evidence/F00-SIL-M02-R101/SHA256SUMS) · [Raw checksums](../../evidence/F00-SIL-M02-R101/RAW_SHA256SUMS)

### Stage C handoff and traceability

Do not schedule another close trial automatically. EXP-001 stays accepted. Carry the shutdown crash as an unresolved lifecycle finding. Pursue the ImGui destructor failure only if orderly Kit closure is needed for the Stage C card's teardown acceptance. Keep containment and orderly close outcomes distinct.

For a separately authorized Stage C dependency trial, first recover the exact R70 image `sha256:445a1f62e4e098552651ed86ca4d6db233b12053d69fb1648211de3136e2b625`, retained underlay with its build/source trees, and sealed M04A install and wrapper required by the R81 verifier. These inputs were absent locally at R101 and no recovery was attempted. Compare the install fingerprints, close dependencies for the chosen vehicle/sensor scope, and prepare the R86 fresh episode and R81 dependency-only render before PD release. Keep M04A/native execution and any Stage D grant withheld. No frozen F00 row closes from this trial. [R98 Stage C sequence](../F00-SIL-M02-R98/INTEGRATED_TRANSITION.md) · [Exact install fingerprints](../../evidence/F00-SIL-M02-R70/install-identities.json)
