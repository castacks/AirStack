# RRM-C001-F00 — M02-SIL-R99

## F00-SIL-EXP-002 result

**2026-12-07 UTC · INCOMPLETE — process-monitor false positive before Kit initialization. Scoped containment PASS.** One authorized dispatch was attempted under PD-R99-RELEASE from `4677be15f`. No additional attempt was started.

The bound R93/R97 simulator object, pinned Isaac 5.1 image, Compose render, local-root manifest and R98 hook matched preflight. The new generation retained the 120-second sleep entrypoint, approved GPU, UID/GID 1234, zero capabilities, expected mounts, no physical device observed and no default route. At prelaunch check, the observed workspace age against the PD-confirmed 24-hour duration left approximately 1,935 seconds. The PD retained emergency OSMO fallback. It was not used. [Input identities](../../evidence/F00-SIL-M02-R99/inputs.json) · [Idle isolation](../../evidence/F00-SIL-M02-R99/idle-isolation.txt)

| Acceptance criterion | Result |
|---|---|
| Approved paused Kit initialized | **INCOMPLETE.** The exec entered the Jazzy environment setup. No Kit Python process or startup log was observed before abort. |
| Close reached application and was acknowledged | **INCOMPLETE.** No close request was sent. |
| Shutdown diagnostics show no unresolved fatal error | **INCOMPLETE.** Kit foreground log was empty. Docker logged the recurring NVIDIA result 11 at teardown. |
| Foreground exit zero | **FAIL.** The interrupted foreground exec exited 137 during containment. This was not a measured exit from application close. |
| Kit and exec absence before idle stop | **INCOMPLETE.** The launch wrapper and helper remained present at stop dispatch. There was no completed Kit close to verify. |
| Remaining container stopped | **PASS for containment.** Full-ID SIGTERM stop succeeded. Docker recorded exit 143, PID zero, no restart or OOM. |
| Final process and cgroup absence | **PASS.** All four pinned processes reported exit via pidfd and the bound cgroup disappeared. Final running inventory was empty. |
| Isolation | **PASS for observed idle/setup interval.** No PX4, MAVROS, robot graph, vehicle, sensor or native guard startup was observed. Kit-runtime isolation was not exercised. |

The abort was caused by the observer's entire-command-line regex, which matched the last argument of `/usr/bin/python3 /usr/bin/register-python-argcomplete ros2`. The sole matching process was the shell-completion registration helper invoked during Jazzy setup. The monitor confused the command being registered with a running executable. The R98 hook had not run. The smallest correction is to recognize actual executables/interpreter script paths, or exempt this exact expected helper argv while retaining detection of actual `ros2 launch`, PX4 and MAVROS. Offline replay confirmed the false positive and checked the narrow proposed exception against operational process examples. No change was deployed. [Process snapshots](../../evidence/F00-SIL-M02-R99/process-observations.jsonl) · [Classifier replay](../../evidence/F00-SIL-M02-R99/process-classification.txt)

### Shutdown timeline

| UTC | Event |
|---|---|
| 19:02:25.045449635 | Idle container started. |
| 19:02:25.581925 | Kit exec dispatched. |
| 19:02:25.744471 | Monitor aborted, approximately 162.5 ms after exec dispatch. |
| 19:02:25.745101 | Scoped Docker stop requested against the verified full ID. |
| 19:02:25.789443153 | Docker container state recorded exit 143. |
| 19:02:25.806521 | All bound pidfds reported exit and cgroup removal was observed, **61.4 ms** after stop request. |
| 19:02:26.017536 | Stop mechanism success collected. |

The foreground exec status 137 is separately recorded. The 61.4 ms receipt is for containment during setup. It supplies no Kit close result or operational stop bound. Raw evidence is in `/osmo/data/output/rrm-r99-kit.j9cimq4o`. Local Docker events were retained. Authenticated OSMO task logs were unavailable from this workspace. [Docker events](../../evidence/F00-SIL-M02-R99/docker-events.txt) · [Stop receipt](../../evidence/F00-SIL-M02-R99/stop-result.json) · [Checksums](../../evidence/F00-SIL-M02-R99/SHA256SUMS)

**Next decision.** Keep integrated Stage C held. Review the targeted observer correction offline and seek separate PD release for any further EXP-002 attempt. R97's scene-only acceptance stands. R99 adds scoped setup containment evidence. It closes no frozen F00 requirement and supplies no new integrated admission evidence. [R98 integrated transition](../F00-SIL-M02-R98/INTEGRATED_TRANSITION.md)
