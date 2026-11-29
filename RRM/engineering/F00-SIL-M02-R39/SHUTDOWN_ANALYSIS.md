# M02-R39 — stop-timeout diagnosis

**Confirmed:** original MAVROS accepted the recorded shutdown signal and remained non-zombie beyond the three-second process-stop limit. **Unresolved:** the internal shutdown stage that kept the process alive. R38's matched instrumentation never loaded, so it did not cause this failure.

A separate RRM defect is confirmed and corrected offline: a SIGINT-pending process was treated as a restored original, allowing premature native restoration and a false completion marker. That defect caused misleading restoration reporting and the wrong recovery ordering; it does not explain MAVROS's own shutdown duration.

## Process, signal and completion chronology

Target was the authenticated OSMO `airstack-live-replan-ore-proj-one-gpu-5/workspace`, pod731047909eaa4a4c-9518aac32121470f. R39's authenticated query again associates the current workspace with that running target. The Docker daemon was inspected only after this association. No workflow/container lifecycle action occurred.

The original MAVROS process was host72464/container19635, start ticks154999163, executable SHA256f9169b41f3759561205ca3443f9defbe5ee55203cc2e2aa71968e4f3e5c52c94. Parent was host72398/container19569: ROS launch `desktop_bringup robot.launch.xml`. Native105537/container21821 had previously been started independently and was stopped first. ContainerPID1was sleep infinity; stopping a child did not itself stop/recreate the container.

| Observed event | UTC2026-11-29 | What it establishes |
|---|---|---|
| MAVROS stop-attempt entry |22:47:56.089171621|Identity-checked stop helper requested for the exact original process|
| Retired MAVROS log: signal_handler(SIGINT/SIGTERM) |22:47:56.188034382|The ROS deferred signal worker consumed a signal notification; generic log text does not itself distinguish signal number|
| First monitor timeout received |22:47:58.150382198|State estimate timed out, health receipt_wall_timeout, monitor-local pause generation5|
| Three-second helper failure recorded |22:47:59.213359608|No process-exit completion within the configured limit|
| Same original process still living |22:47:59.214422803|Executed living() predicate excludes zombie; start ticks/argv match original|
| Parent reports original finished cleanly |22:48:02.2491682|Launch observed successful child completion; not a timestamp of the kernel exit itself|

The newly retained original MAVROS log proves signal notification was processed, about98.863msafter stop-attempt entry. It remained non-zombie at least3.026388safter that log. The6.159997sattempt-to-parent-notice interval is an **upper bound on process-exit latency from attempt entry**, including possible parent observation/reaping delay; it is not an exact six-second teardown measurement. Actual exit is bracketed after22:47:59.214423and no later than22:48:02.249168. These refine the R38 shorthand without changing its historical evidence.

The helper calls os.kill(SIGINT), then assigns a monotonic deadline+3s and polls every25ms. Completion is `/proc/PID` disappearance or stateZ, not service shutdown or parent reaping. A zombie awaiting reaping would have passed. Consequently reaping alone cannot explain the failed three-second check. Non-zombie does not imply continuous CPU execution: MAVROS could be sleeping, blocked or cleaning up. No historical thread-state/stack/scheduler samples identify which.

There is no separately recorded kill syscall timestamp. Given the recorded sender and subsequent signal notification, signal-send timing is causally bracketed by attempt entry and the log, with same-target wall-clock qualifications. Do not set the exact deadline to handler_time+3: the sender can be descheduled after kill returns. `shutdown-analysis.json` preserves all raw stamps, uncertainty and the wider defensible deadline bracket. Wall-clock decimal precision is not established absolute UTC accuracy. Controller/observer monotonic ordering is retained separately.

## What the installed shutdown path supports

Installed Debian packages are MAVROS/libmavconn2.16.0, rclcpp28.1.23 and rmw_fastrtps_cpp8.4.5 with exact build revisions in `current-process-metadata.json`. Vendor MD5 manifests match the relevant installed binary payloads; original MAVROS ELF SHA256matches R38 and has build IDdf3d72fb167137319a968f68edb917168cea1229. This establishes payload identity, not a reproduced upstream build.

The version-tagged [rclcpp signal-worker source](https://github.com/ros2/rclcpp/blob/28.1.23/rclcpp/src/rclcpp/signal_handler.cpp) places this log before calls to Context::shutdown. The [MAVROS main](https://github.com/mavlink/mavros/blob/2.16.0/mavros/src/mavros_node.cpp) spins its executor, then shuts down and unwinds node ownership. The [UAS implementation](https://github.com/mavlink/mavros/blob/2.16.0/mavros/src/lib/mavros_uas.cpp) cancels and joins its executor thread during destruction; the [router destructor](https://github.com/mavlink/mavros/blob/2.16.0/mavros/include/mavros/mavros_router.hpp) shuts down its I/O runner, whose [implementation](https://github.com/mavlink/mavros/blob/2.16.0/libmavconn/include/mavconn/io_context_runner.hpp) can join an owned worker. Installed ELF symbols support the existence of these shutdown/join paths.

These are possible waiting stages, **not a located historical blocked thread**. The version-tagged source is reference evidence; installed binary build equivalence was not reproduced. No fixed six-second shutdown rule was established. Absence of a later executor log cannot prove where execution stopped, especially during logging/context teardown. DDS/node/plugin destruction and scheduling contention remain possible contributors; neither has transaction- or thread-level R38 evidence.

The installed launch implementation logs clean completion after awaiting its subprocess protocol's completion future (`launch-completion-semantics.json`). This reinforces the distinction between kernel exit and parent notification. There is no evidence of an OSMO/container restart, forced kill, MAVROS respawn or changed binary. R38 recorded zero candidate starts and zero journals; attributing the stop delay to librrm_matched or the diagnostic guard would contradict those facts.

## Independent safety stop and restoration

Monitor receipt_wall_timeout arrived about2.061safter the MAVROS stop-attempt entry and1.063sbefore helper failure. This establishes a safety-stop condition independently of whether MAVROS would eventually exit under3s. The record is consistent with ROS data flow stopping during shutdown; it does not separately timestamp service closure or prove the exact instant odometry ceased. No monitor threshold was bypassed or relaxed.

The faulty R38 rollback counted a still-living, SIGINT-pending server as restored, then started original native before a functioning server was verified. The first completion marker was premature. Native subsequently emitted STARTUP_DEADLINE at22:48:09.581759. The first original MAVROS restoration was performed at22:49:02.445527after clean-exit confirmation. There was no second native start/reset and no diagnostic retry.

R38's final sample showed connected/disarmed/ON_GROUND, healthy monitor/no escalation and nativefalse/STARTUP_DEADLINE. R39 read-only process metadata confirms the same restored native27654/host133203/start157002977 and MAVROS27734/host133553/start157009300, original hashes, domain1and no diagnostic preload/flags. R39 did not repeat a generic ROS safety observation; those health/readiness values remain explicitly the bounded R38 snapshot. Native's terminal-latch semantics imply it cannot obtain a fresh initialization episode merely by waiting. No current READY or independent stationarity claim is made.

## Failure classification

| Mechanism | Finding |
|---|---|
| Signal never delivered/handled | Inconsistent with the retired process's deferred notification log |
| Post-signal MAVROS/ROS teardown outlived3s | Confirmed at process level; exact internal stage unresolved |
| Parent reaping alone | Cannot explain3sfailure because zombie counts as completion; may contribute to later log delay |
| Container lifecycle | No supporting evidence; selected container and simulator/PX4 identities persist |
| Instrumentation library effect | Excluded for this session: no library activation or candidate startup occurred |
| RRM deployment/restoration sequencing | Confirmed independent defect; corrected offline |
| Resource contention | Unresolved; no contemporaneous scheduling/CPU/thread trace |

The missing evidence for finer shutdown localization is a thread/phase witness during a naturally occurring, separately authorized shutdown. A current healthy process stack would not reconstruct that past state. R39 neither repeats a shutdown nor attaches a debugger/tracer to manufacture it.

## Offline correction and readiness

`recovery.py` and `controlled_session_candidate.py` implement the narrow correction, with `RESTORATION_CORRECTION.patch` showing the exact delta from the preserved R38 driver. The original R37stop helper and its3sdeadline are unchanged. Candidate native libraries, parameters,250msreadback deadline, monitor limits and F00guard behavior are unchanged; no binary is rebuilt/redeployed.

The coordinator records stop-requested state before invoking the helper; never calls a shutdown-pending process restored; verifies identity/original payload; restores server first; requires fresh, safe, post-restoration MAVROS/ground/monitor observations before one native restoration; reserves each launch attempt before calling it; and never retries failed launches or resumes capture after a critical stop. Pending/unknown exits report RESTORATION_INCOMPLETE_STOP instead of a success marker. The existing8sbounded passive observation budget is used only for rollback observation, not as an extended process-stop limit.

**20offline tests PASS:**13coordinator scenarios plus7tests executing the candidate's actual rollback AST using injected process/time/launcher fixtures. They cover R38's pending stop, late exit/no retry, absent/zombie processes, PID reuse, failed launches, invalid original payload, observation errors, stale/missing safety, server-before-native ordering and a permanently latched capture failure after successful rollback. No test signals or starts a SUT process. The initial integration harness omitted an injected class, causing positive cases to fail; that development output is preserved, and final passing output is separate.

The correction fixes RRM reporting/ordering; it does **not** shorten MAVROS shutdown, establish a safe unchanged matched redeployment, or determine the seven historical readback timeouts. Candidate qualification is offline only. Do not run the candidate's retained one-shot R38 main on the current target.

## Smallest next action

See `NEXT_ACTION.md`: request one original-native-only recovery after a fresh lightweight, safe MAVROS preflight, leaving MAVROS running. This is the smallest recovery of the current terminal startup episode and does not claim matched capture. Exact R37server hooks still need process initialization; current in-place activation is unsupported. A matched session should be integrated into an already planned, separately authorized startup rather than repeating the demonstrated disruptive shutdown. No operational action is authorized or executed in R39.

All29requirement mappings/criteria, M01-SF01and protected history remain intact.0PASS/0FAIL/28INCOMPLETE-BLOCKED/1exclusion. No flight, signal, reset, parameter change, truth activation, deployment or push.
