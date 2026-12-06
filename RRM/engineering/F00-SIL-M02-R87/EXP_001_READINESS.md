# RRM-C001-F00 — M02-SIL-R87 experiment readiness

F00-SIL-EXP-001 is held. This checklist records a configuration review without a simulator run and makes no F00 verification claim.

| Gate | R87 disposition |
|---|---|
| Immutable workspace admission | Local checkout, daemon and pod identity observed. Owner-issued OSMO workflow/task attempt, worker/pool and outer image binding remain open. |
| Approved experiment scope | R87 specifies a paused simulator-only experiment with C/D inhibited. The separate EXP-001 directive was unavailable for matching exact launch, observation cutoff, and stop parameters. |
| Artifacts | See the [identity matrix](../../evidence/F00-SIL-M02-R87/artifacts.md). R70 and its retained installs are required and unavailable. |
| Static simulator settings | The R72/R74/R78/R79/R81/R84 Compose chain rendered in review mode. It selected the pinned Isaac reference, UID/GID 1234, one GPU by UUID, read-only original scene target, no privileged mode, all capabilities dropped, no explicit physical-device map or port publication, and an internal bridge. The R79 bin is the sole writable simulator host bind, with the PX4 executable overlaid read-only. Actual runtime device, route and isolation evidence is pending. |
| Paused selection | R84 rendered `PLAY_SIM_ON_START=false` with idle `/bin/sleep infinity` entrypoint. Default review services were simulator and monitor. The experiment workload itself is simulator-only and the monitor has separate ownership. All simulator bind sources exist, including the restored scene and R79 staging directory. Robot, episode and authorization bindings used review placeholders. No execution fingerprint was issued. |
| C/D inhibition | The default R84 profile excludes robot. The review-only `stage-c` render selected R81 with `hold`. No active episode, reviewed fingerprint, or Stage D grant was staged. No release was attempted. |
| Stop and observation | R82/R83 controls and R84 B-only stop procedure are tracked. A reviewed EXP-001 stop requires exact simulator scope, named stop authority and fallback, a hazard-based bound and independently captured exit and descendant absence. The monitor and recorder must remain outside the stop scope. Effective monitor coverage and external recorder availability are unverified. **STOP BOUND UNVERIFIED.** |
| OSMO log export | Workspace stdout and daemon log sinks were observed locally. Workflow/task log export and independent durable observation remain unverified. |
| Authorization | Keep startup held for a separate PD review once the above dependencies are resolved. |

[Workspace and startup observations](../../evidence/F00-SIL-M02-R87/workspace.md) · [Static Compose results](../../evidence/F00-SIL-M02-R87/static-compose.txt) · [R84 admission](../F00-SIL-M02-R84/ADMISSION.md) · [R84 simulator stop procedure](../F00-SIL-M02-R84/STAGE_B_C_PROCEDURE.md#containment-observation-and-closure)
