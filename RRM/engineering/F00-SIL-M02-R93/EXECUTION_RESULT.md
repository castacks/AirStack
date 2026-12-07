# RRM-C001-F00 — M02-SIL-R93 execution result

**2026-12-07 UTC · PASS — bounded idle-container isolation and scoped teardown. NO-GO for Kit startup under this release.**

PD-R93-RELEASE cleared the before-create hold using PD-provided workflow ownership and active-task evidence. The named workflow was `airstack-live-replan-ore-proj-one-gpu-8`, UUID `1b9e448c51d846f9987876584934212d`, with one active workspace task as reported by the PD. The locally observed hostname prefix `1b9e448c51d846f9` matched the workflow UUID prefix, and pod UID `bedae0dc-8136-4052-a2bf-32cfed5c8f24` and daemon `f9258f7e-68d7-41df-88f7-80b9872afa4d` matched R93. The workflow association combines local observations with PD-supplied control-plane evidence. [Earlier scope hold](INSPECTION_DISPOSITION.md)

| Check | Runtime observation |
|---|---|
| Actual generation | Full ID `075d116707895fa755e04818a1080f39152d5d6fe8bc2da6e32b6d115470a968`, pinned Linux/amd64 Isaac image. Before start, inspect established `/bin/sleep 120`, no restart, disabled health check and the intended project/service labels. Sleep duration was the only intentional configuration deviation. |
| GPU and privilege | NVIDIA runtime exposed exactly the expected Blackwell GPU UUID `GPU-71edb8ba-b842-8a6d-0d22-b0a134970d1c`. The inspection ran as UID/GID 1234, with zero capability bits across all sets, no-new-privileges active, seccomp filtering, and privileged mode false. |
| Devices and mounts | Only NVIDIA and standard container device nodes were enumerated. No USB, serial, mapped physical device, CAN interface or host control socket was observed. The seven approved binds and modes matched. Only the staged PX4 bin directory was writable among the host binds. The PX4 executable overlay remained read-only. |
| Network | Separate network, mount and PID namespaces. Internal isolated bridge, one member at `172.31.0.200/24`, no published port, no active default route. The namespace listed `tunl0` in addition to `eth0` and `lo`. It carried no traffic and had no captured route. Interface flags were not recorded. No active egress test was performed. |
| Process scope | Only Docker init and `/bin/sleep 120` at rest, before and after inspection. No Kit, PX4, MAVROS, ROS robot service or guard was invoked. |
| Scoped teardown | SIGTERM stop issued once to the full ID at `15:37:46.272553 UTC`. Docker recorded exit at `15:37:46.315047717 UTC`, status 143, PID 0, no restart or OOM. At `15:37:46.333417 UTC`, both generation-bound pidfds reported exit and the original recursive cgroup had been removed. Request to positive absence was 60.9 ms on this idle run. No running container or replacement remained. The exited object was retained. |

[Actual container configuration](../../evidence/F00-SIL-M02-R93/created.json) · [Runtime inspection](../../evidence/F00-SIL-M02-R93/runtime.txt) · [Teardown receipts](../../evidence/F00-SIL-M02-R93/stop-result.json)

The local container log recorded an NVIDIA `driverInitFileInfo` / `init` diagnostic with result 11 around teardown. GPU enumeration succeeded. Its relevance to Kit initialization is unverified. The scoped Docker and container logs are retained. OSMO website task logs were unavailable from the workspace, which has no authenticated OSMO client. Raw local output is in `/osmo/data/output/rrm-r93-idle.ZpF5ozzb`, with checksums committed. [Container diagnostic](../../evidence/F00-SIL-M02-R93/container.log) · [Raw output manifest](../../evidence/F00-SIL-M02-R93/raw-output-sha256.txt)

**Next Kit decision.** Accept the idle isolation gate for this bound configuration. Keep Kit held for a separate PD execution decision under R91, with the probe, recovery arrangement and cutoffs reviewed for loaded Kit. Investigate the NVIDIA diagnostic during the authorized Kit initialization observation and abort if GPU initialization fails. This idle result supplies no Kit timing qualification and closes no F00 requirement. Stage C/D remain held.
