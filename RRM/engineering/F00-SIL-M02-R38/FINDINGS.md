# M02-R38 result — stopped during baseline shutdown

**The matched-capture success criterion was not achieved.** The one authorized session reached original-component shutdown, then stopped before the capture anchor, either instrumented startup, or any matched journal. The R37 offline binary qualification remains valid within its stated scope; this session does not qualify live deployment or identify the historical250msreadback cause.

The current startup/restoration procedure is **not ready for another unchanged attempt** on this target: original MAVROS outlived its3sstop allowance, and its interruption triggered the unchanged safety monitor before any diagnostic could start. No retry, stronger signal, reset, parameter repair, truth activation or flight command occurred.

## Provenance and prerequisites

Authenticated OSMO query confirmed `airstack-live-replan-ore-proj-one-gpu-5/workspace`, workflow UUID731047909eaa4a4c97f9d98b432c4248, task9518aac32121470fafc278f26b5ac1fa and local workspace pod731047909eaa4a4c-9518aac32121470f. Only after that association was the selected robot Docker identity used. The robot image remains d3580be0... and the simulator image dfe91c2e.... This was the reusable lightweight compatibility preflight, not a new full image qualification.

The exact accepted archive SHA256 is `151ca3e8665d7cba0597d95a6fe3dd698cafc45a9f1c269c6b1992cae599b0b5`. Candidate interposer76eb3c78... and native plugin0af97206... match all checksums. Every pinned SDK/header/library hash matched ROS2Jazzy/x86_64/Fast DDS2.14.7. The archive was extracted only under `/tmp/rrm-r38-session-20261129/package`; no installed library or operational configuration was overwritten. Original guard/control and installed Client projections remain exact;250msreadback deadline and all safety predicates/latches are unchanged.

The active FCU path was `udp://:14541@172.31.0.200:14581`, empty GCS URI, target system2, and the peer was the Isaac/Pegasus container on the internal Docker network. Active PX4 PID94240 is the simulator93582 child, `px4_sitl_default`, instance1. Selected processes had no serial/hardware FD; container privilege alone was not treated as proof of hardware absence. Simulator truth-output environment remained empty, and simulator source fingerprints matched the recorded R20 chain. The current preflight observed connected/disarmed/ON_GROUND, healthy monitor/no escalation, native STARTUP_NOT_VERIFIED. Task silence was not treated as evidence that authority was absent.

Original executable/plugin copies, full private original environments, argv, parameter bytes/hashes and DDS profile were preserved in the robot's0700temporary private directory, snapshots0600. Full private environments are not committed. Launch-chain inspection inside the correct container namespace established the selected no-respawn/no-required-exit-shutdown path. See `preflight.json`, `package-backup-preparation.*`, `live-launch-chain.*` and `supervision-verdict.json`.

## Observed chronology

| Event | UTC2026-11-29 | Evidence |
|---|---|---|
| Original native SIGINT attempt begins |22:47:55.798160|deployment record; container21821/host105537|
| Original native confirmed stopped |22:47:56.088903|packaged stop helper returned0|
| Original MAVROS SIGINT attempt begins |22:47:56.089172|container19635/host72464|
| First received safety timeout |22:47:58.150382|state_estimate_timed_out=true; health receipt_wall_timeout; monitor generation5pause submission observed|
| Stop helper fails its3sbudget |22:47:59.213360|STOP_FAILED_NO_KILL_NO_RETRY; no capture anchor/start|
| First original native restoration mapping verified |22:47:59.604557|container27654/host133203; exact original plugin|
| Original MAVROS clean exit logged |22:48:02.249168|retained original launch log; no escalation|
| Restored native emits STARTUP_DEADLINE |22:48:09.581759|original native log; no subsequent native restart|
| First original MAVROS restoration starts |22:49:02.445527|original exit/config verified; no prior server-restoration start|
| Final scoped snapshot |see final-restored-state.*|all8channels present,17callbacks/0.928s, no sampled fault|

`shutdown-timeline.csv` retains raw wall/monotonic stamps and qualifications. The clean-exit log is about6.160safter the stop-attempt entry, not a precisely measured SIGINT-to-exit duration: actual signal-send time is internal to the helper. It is3.036safter the helper failure. The monitor fault was received1.063sbefore that failure while the synchronous helper was already stopping MAVROS. No instrumented component existed during this interval; there was no diagnostic activation after the safety stop.

The raw concurrent observer retained92callbacks. It witnessed6timeout indicators,6nonhealthy reason messages and1active monitor intervention message. Escalation/deadline flags were false in received messages; that does not establish uninterrupted safety through the subsequent observation gap. The monitor's accepted pause is its own preexisting safety behavior, not a Codex flight/task command. Zero task-status callbacks does not establish no active task. Callback publisher GID was unavailable in the installed rclpy metadata; targeted endpoint identities are retained separately in the raw observer stream.

## Restoration outcome and an orchestration defect

**Original binaries, argv, environment, configuration and service availability were restored and verified. Private startup state was not restored.** Native is now133203/container27654/start157002977; MAVROS133553/container27734/start157009300. Native maps original plugin5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b. Original native executable5badb2bb... and MAVROS executablef9169b41... match backups. No diagnostic preload/prefix/flags remain; no candidate DSO is mapped. Simulator93582/start155896269 and PX494240/start155898464 are unchanged.

The first session record's `original_components_restored` marker was premature. Its rollback branch treated the SIGINT-pending original MAVROS as restored because its PID was still alive. MAVROS subsequently exited. Native had already been restored before server availability; its10soriginal safe-startup window expired before the first original MAVROS restoration. That new STARTUP_DEADLINE is a separate startup episode, not historical readback recovery or a newly verified original requirement violation.

After read-only confirmation of clean exit and intact original files, the first outstanding original MAVROS restoration was completed. This was its **first original restoration start**, not another diagnostic attempt or shutdown retry. Native was not started a second time; its fail-closed latch remains intact. The late-exit check, first-server restoration record and final snapshot supersede the premature marker; raw history was preserved without rewriting it.

Final17callback snapshot: connected=true, armed=false, landed_state=ON_GROUND; state_estimate_timed_out=false, health=healthy, pause escalation/deadline=false and intervention inactive/acknowledged. Native ready=false/STARTUP_DEADLINE. This bounds the final observation only; the MAVROS interruption prevents a continuous connection/armed/landed claim across the gap. Physical stop/stationarity remains UNVERIFIED. No READY was forced.

The passive observer exited1on requested SIGINT with rclpy ExternalShutdownException. Its raw stream is preserved but lacks a clean final summary and is not a lossless capture. That cleanup exception is separate from the13received critical safety messages. Its process absence was verified; it is not silently counted as a healthy capture. The session wrapper's exit0 is likewise not mission success; explicit result-summary.json is authoritative.

Original-process log FDs remain open to preserved diagnostic inodes. The session output directory was renamed out of the checkout to `/tmp/rrm-r38-runtime-output-20261129` without restarting or modifying either original component. Public snapshots/logs are committed; private backups remain outside Git. No instrumentation needs unloading because none was loaded.

## Matched timing and qualification

There are **0instrumented starts,0matched requests and0native/server journals**. Per-request latency tables, native futures/removal races, acquisition distributions and instrumentation CPU/RSS overhead are unavailable, not zero. R34's seven timeouts retain their prior unresolved classification. Server delay, DDS delivery, client scheduling and pending-request race are neither proved nor excluded here. Absent events cannot identify a cause when capture never began.

The new confirmed finding concerns the deployment procedure: its3sMAVROS stop assumption was not met, and a process with pending shutdown was misclassified as restored. No readback safety-logic correction or250msdeadline increase is justified.

## Minimum correction and next decision

A narrowly scoped **offline-only restoration policy** now distinguishes STOP_REQUESTED from a verified running original. Nine deterministic regressions pass: slow exit cannot count as restoration, no duplicate server start, first original server restoration only after confirmed exit, native held until server admission, no retry of failed restoration, no second native start/reset for a terminal latch, identity failure stops, and critical/failed shutdown can never resume capture. See restoration_policy.py and offline-restoration-regression.*. It has no process/ROS/file APIs and was not installed into the running system. The executed R38 driver is retained as historical source, including its documented defect; do not rerun it.

Before another live attempt, review a shutdown/restoration sequence with explicit bounded exit confirmation and server availability before the one native start. The observed interruption already crossed the unchanged monitor's receipt timeout: merely increasing the process-stop wait would still require aborting this capture. The next PD decision must resolve that deployment/safety incompatibility or approve a separately qualified observation method that avoids this interruption. No watchdog waiver, threshold increase, SIGKILL escalation or fresh diagnostic startup is authorized or performed here. A native restart to obtain another startup episode also requires separate authorization; do not repair/reset this latch.

All29original mappings/acceptance/history columns, M01-SF01 and the unrelated roadmap edit are preserved. Requirement status remains **0PASS/0FAIL/28INCOMPLETE-BLOCKED/1EXCLUDED**. This diagnostic interruption is not an original acceptance-test FAIL. No push.
