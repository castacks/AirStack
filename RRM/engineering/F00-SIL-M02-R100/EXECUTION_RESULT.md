# RRM-C001-F00 — M02-SIL-R100

## F00-SIL-EXP-002 result

**2026-12-07 UTC · FAIL — orderly close exceeded the trial cutoff. Scoped containment PASS.** Predecessor R99 at `fab4bce5d`. One retry was executed under PD-R100-RELEASE.

[Process identity correction](process_identity.py) examines the resolved executable, argv[0] and Python's script/module position. It does not classify arbitrary arguments as processes. The R99 replay accepted the exact autocomplete helper. The regression cases still rejected actual PX4, MAVROS, ROS launch, component-container and native interface/guard identities. All 22 existing R82 observer/containment fixtures passed. The live launch passed the same Jazzy helper without an abort. [Offline checks](../../evidence/F00-SIL-M02-R100/observer-checks.txt) · [Live process observations](../../evidence/F00-SIL-M02-R100/process-observations.jsonl)

The approved Compose digest, image, local-root manifest, original USD/texture hashes, mounts and R98 close hook matched preflight. At dispatch preparation the PD-confirmed 24-hour allocation less observed workspace age left an estimated 1,728 seconds. The same R93/R97 bound object ran a fresh generation of the 120-second idle wrapper and one Kit exec. Scoped Docker control was available and the PD retained the established website fallback. [Inputs](../../evidence/F00-SIL-M02-R100/inputs.json)

| Acceptance criterion | Result |
|---|---|
| Approved paused Kit initialized | **PASS.** Kit completed startup in 8.946 s with fast shutdown disabled. The pause probe returned 11 stopped samples across 10.009 s. Physics time and step stayed zero. |
| Original scene | **PASS.** Kit composed the exact scene as a used layer and reported a valid World stage. All three local textures resolved and OmniPBR returned a valid module. |
| Close reached app and was acknowledged | **PASS.** The close file was delivered. The hook acknowledged the request after 59.0 ms on the shared monotonic clock. |
| Shutdown diagnostics | **INCOMPLETE.** Kit logged its application shutdown marker and 62 extension shutdown entries. Extension shutdown was still progressing at the cutoff. The log warned of a USD stage reference count of 2 during close. It reported no fatal error before containment. The warning's effect on a completed close is unverified. |
| Foreground exit zero | **FAIL.** The foreground exec returned 137 during fallback containment. No natural application exit was observed. |
| Kit and descendants absent before container stop | **FAIL.** The bound Kit Python and wrapper processes were still present at Docker stop dispatch. |
| Container stopped | **PASS for containment.** A single full-ID Docker stop succeeded. Docker recorded exit 143 and PID zero. |
| Final cgroup and process absence | **PASS.** All four bound pidfds signaled exit, the recursive cgroup showed `populated 0`, and no running or replacement container remained. |
| Isolation | **PASS for observed scope.** The R97 scene-only configuration retained the named NVIDIA GPU, UID/GID 1234, zero capability sets, no-new-privileges, approved binds and isolated network. Process sampling observed no excluded workload. Stage C/D remained held. |

[Kit foreground log](../../evidence/F00-SIL-M02-R100/kit-foreground.log) · [Pause samples](../../evidence/F00-SIL-M02-R100/pause-and-scene.jsonl) · [Material evidence](../../evidence/F00-SIL-M02-R100/material-resolution.json) · [Isolation](../../evidence/F00-SIL-M02-R100/idle-isolation.txt)

## Shutdown timeline

| UTC | Event |
|---|---|
| 19:05:52.713906 | Kit foreground dispatch. |
| 19:06:14.286124 | Operator requested application close after scene and stable pause evidence. |
| 19:06:14.345156 | Application acknowledgment, UTC derived from the same monotonic clock as request. Observer received it at 19:06:14.438928. |
| 19:06:14–19:06:29 | Pegasus entered the normal close path and Kit advanced through extension teardown. |
| 19:06:29.322027 | Scoped Docker containment dispatch, **15.036 s** after the close request. |
| 19:06:30.370344847 | Docker recorded container exit 143. |
| 19:06:30.373939 | Verified bound process exit and recursive cgroup absence, **1.052 s** after the Docker stop request. |
| 19:06:30.736096 | Stop mechanism result collected successfully. |

The same NVIDIA result 11 diagnostic recurred near teardown. Kit GPU startup and the pause observation succeeded. The measured 1.052 s applies to this scoped fallback only. It establishes no operational stop bound and no supported application-close duration. [Close request](../../evidence/F00-SIL-M02-R100/close-request.json) · [Close acknowledgment](../../evidence/F00-SIL-M02-R100/close-ack.json) · [Stop receipt](../../evidence/F00-SIL-M02-R100/stop-result.json) · [Docker events](../../evidence/F00-SIL-M02-R100/docker-events.txt)

Raw output is in `/osmo/data/output/rrm-r100-kit.hdruv49t`. Authenticated OSMO task export was unavailable from the workspace. Local evidence and both checksum manifests were preserved. [Checksums](../../evidence/F00-SIL-M02-R100/SHA256SUMS)

**Next decision.** Keep Stage C/D held. If PD authorizes another orderly-close trial, review a longer cleanup allowance within the fixed idle lifetime, reserve time for scoped fallback, and retain the same observer and scene. R100 shows active teardown at 15 s. It does not establish a sufficient replacement interval or prove a hang. No retry was started. EXP-001's scene-only acceptance stands and no frozen F00 row changes. [Integrated transition](../F00-SIL-M02-R98/INTEGRATED_TRANSITION.md)
