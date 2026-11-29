# M02-R22 remote target verification and unavailable-workflow stop

Starting baseline: 41e10967fa3dc9d552a8f74ec258c71beeece4f2; branch ore_proj. Standing PD authority covers bounded read-only diagnostics. Task 1 explicitly requires an unavailable-workflow stop.

## Authenticated control-plane result

One OSMO workflow query used /osmo/usr/bin/osmo with OSMO_CONFIG_FILE_DIR=/osmo/login/config. The mounted CLI is outside PATH. Credential contents were neither read nor copied. Query started 2026-11-29T18:07:05.279650+00:00 and finished 18:07:06.994768+00:00, exit 0, 3213 stdout bytes, zero stderr bytes, 15-second outer timeout. Raw response, command, times and SHA-256 are retained under RRM/evidence/F00-SIL-M02-R22. No remote exec was attempted after this result.

Workflow airstack-live-replan-ore-proj-one-gpu-4, UUID bd3136cd8e5e432f8d1071233e148a34, pool airstack/backend default, and task workspace retry 0 both report FAILED_CANCELED. The API states 'Task was canceled by user: oabolade.' Its end_time is 2026-11-29T12:37:01.420827 (API timestamp has no explicit timezone suffix). Workflow start_time is 2026-11-28T16:47:10.384969. Pod bd3136cd8e5e432f-f0ef8a08b1784733 and task UUID f0ef8a08b1784733a410ad6c45f18390 reconcile with the historical R19/R20 workspace identifier. This confirms the selected run identity and terminal scheduler status; it does not prove current process/device state or full submitted image/configuration identity.

This is a remote control-plane blocker, independently established from local Docker. The earlier R21 local-daemon observation did not establish remote state. No currently active robot, Isaac/Pegasus, PX4 or domain-1 interface was verified in R22. No replacement workflow was selected, restarted or recreated.

## Measurement disposition and startup continuity

Tasks 2–6 requiring new runtime data are deferred under the explicit Task 1 stop. No new safety messages, endpoint snapshots, task statuses, guard transitions, process timestamps or stationarity measurements were captured. R20 retained 240 callbacks across eight channels, false readiness/STARTUP_DEADLINE, monitor healthy/no timeout/escalation and MAVROS connected/disarmed/ON_GROUND; those remain historical observations only. R20 task silence remains unresolved. Cancellation does not establish a safe physical outcome, disarm or absence of authority.

Historical M03 identifies a dependency-window miss and terminal native latch; its earlier recorded 10.0-second guard deadline preceded a recorded heartbeat by 19.276162179 seconds. R19/R20 later status is consistent with latching but does not independently reconstruct the initialization transition. The matching workspace identity and absence of reported task retries do not prove native-process continuity. No new startup episode or persistent current latch can be confirmed now. The configured 10-second implementation deadline is not promoted into an original acceptance criterion. M01-SF01 remains OPEN.

## Requirements and truth decision

The accompanying 29-row assessment preserves every R20 field and criterion and appends R22 evidence, disposition and missing evidence. Counts remain 0 PASS / 0 FAIL / 28 blocked-not-tested / 1 exclusion. No qualifying stimulus or complete acceptance interval was observed in R22. In particular MAP-016 watchdog/stop, MAP-022 monitor/disarmed-time and MAP-023 configuration identity have no new functional acceptance evidence; a scheduler cancellation does not satisfy them.

No new claim about active independent rigid-body truth is possible. Retain R20's unimplemented proposal: an identified existing same-run output is preferable; otherwise bound the existing PhysicalTruthCapture constructor (128 records, 3 MiB, 8 seconds) and initialize with a dedicated ISAAC_SIM_TRUTH_DIR, subject to isolated qualification, aggregate evidence limits and separate PD-controlled startup approval. This changes the instrumented configuration and requires explicit identity/frame/clock/ground registration; it does not repair or qualify F00 by itself. Truth enablement, simulator changes and restarts were not performed.

Next executable test, once PD identifies an available authorized target: reconcile its new run/process/image/configuration identities, then reuse bounded targeted endpoint discovery and the R20 safety-only sampler. Keep stationarity-dependent odometry stopped until its admission conditions are resolved. Exact task publisher/type/QoS metadata plus a bounded matching subscription can establish absent/present/silent/received observations, with no inference of exclusive authority or inactive goals from silence. No replacement or restart is authorized by this handoff.

## Preservation and validation

Only new R22 records and a status prefix are introduced. Original criteria, prior evidence, protected software and M01-SF01 are preserved. Validation checks raw-response hashes and exact run/task identity, all 29 original row dictionaries and prior tracked-file bytes against the starting commit. No software change or new sampler was introduced, so no runtime or regression test is claimed. See validation.json. No push.
