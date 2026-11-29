# R37 activation and rollback package — operational execution not authorized in R37

Use only under a separately authorized single controlled simulation-only session. R37 authorizes offline work only. The exact checksummed archive supplies both real DSOs, pluginlib resources, the validator and process snapshot/plan/exec/stop helper; test executables, delay/sink/clock fault libraries and loopback test configuration are excluded from deployment.

## Before any process change

1. Use the existing R24lightweight authenticated OSMO preflight: current workflow/workspace/pod association, selected robot/Isaac/PX4 identities, simulation-only internal UDP FCU, domain1/robot_1, no conflicting active SITL, no flight/task/truth activity, current connected/disarmed/ON_GROUND and healthy safety-monitor/no escalation. The current native latch may be false; do not require READY circularly for passive diagnosis or reset it in place. Independent stationarity is not inferred or waived for later motion-dependent measurements.
2. Extract the archive into a NEW isolated prefix such as `/tmp/rrm-r37-session/<run>/package`; verify archive SHA256, every package SHA256SUMS entry and DEPENDENCIES.json against the actual container paths. This is a narrow SDK/private-ABI and guard-integrity check, not comprehensive robot-image qualification. Stop on mismatch. Verify expected original plugin5173ece... and current actual loaded baseline mapping, unchanged source/config/profile, original MAVROS/native argv and parameter files. Record effective relevant values through existing read-only Get where available; preserve unknown/timeouts explicitly, never infer a mismatch or repair. Resolve material baseline/safety uncertainty before startup.
3. Verify current launch supervision does not respawn/require whole-stack shutdown on the selected process exit. The recorded AirStack respawn_mavros default is false; verify the current effective invocation, not merely that default. Only MAVROS and native process starts/restoration are within the proposed scope; no workflow/container/simulator/PX4 restart.
4. Record original PID/start ticks and both visible host/container identities. Run `component.py snapshot` INSIDE the selected robot container using container-visible PIDs, a private0700snapshot directory outside tracked RRM, and roles server/native. It preserves full original environment privately (0600), original argv/cwd/parameter bytes/hashes, executable copies and original native plugin copy. **Never commit private environment snapshots.** Check source/binary/config backup hashes and original paths remain usable. A conflicting mapping/instrumented baseline is rejected.
5. Prepare a new0700directory `/root/AirStack/robot/ros_ws/.rrm-diagnostics/<run>` with no existing native.bin/server.bin/logs. Required memlock headroom is at least172288bytes native and86272server, plus unrelated process use. Disk output is fixed246272raw bytes plus bounded logs/analysis. No new unspecified performance criterion is treated as PASS; measure CPU/RSS/timing effect and stop on mandatory safety/resource/integrity violations.
6. Arrange continuous bounded passive observation of State/ExtendedState/ready/status and monitor indicators using the existing targeted sampler. Keep no control-service client and issue no task/flight command. Preserve raw times/counts and diagnostic ownership. This package does not replace the existing safety monitor. A forged/self-declared manifest is not a substitute for actual preflight or observation.

Example snapshot commands (substitute verified container-visible PIDs/private path):

```text
python3 package/tools/component.py snapshot --role server --pid <MAVROS_PID> --state /tmp/<private>/server.json
python3 package/tools/component.py snapshot --role native --pid <NATIVE_PID> --state /tmp/<private>/native.json
```

## Exactly one diagnostic startup

The following helpers are executable, but no mutating mode was run operationally during R37. Each mutating invocation requires `--authorized`, representing the later PD session authority, not authority granted by this document.

1. Immediately refresh safe-state observation. Stop original native first and original MAVROS second with the exact snapshot/start-tick check. `component.py stop --authorized --pid ... --state ...` sends only SIGINT and waits≤3s. No kill escalation/retry; if current identity or exit cannot be established, stop and report. Never overlap original/diagnostic instances.
2. After the old processes exit, set ONE common `anchor=time.monotonic_ns()` INSIDE the robot container. Do not spend this eight-second window on broad inspection. The helper accepts original snapshot, extracted prefix, run and anchor; `plan` mode shows only the delta without executing.
3. Start diagnostic MAVROS/server and native promptly through their original executables/argv/env plus reviewed instrumentation. Use detached container execs (do not restart a container). The native SDK still performs its own original safe typed1.0Set/Get initializer; no diagnostic/manual parameter write is permitted. The old latch is not modified in place; this creates a new epoch.

```text
python3 package/tools/component.py plan --state /tmp/<private>/server.json --prefix <prefix> --run <run> --anchor <anchor>
python3 package/tools/component.py exec --authorized --state /tmp/<private>/server.json --prefix <prefix> --run <run> --anchor <anchor>
python3 package/tools/component.py exec --authorized --state /tmp/<private>/native.json --prefix <prefix> --run <run> --anchor <anchor>
```

`exec` replaces its own helper process; launch the two commands as separate bounded/identified detached execs. Snapshot files retain original environment; prospective delta is LD_PRELOAD of librrm_matched for both, and isolated AMENT_PREFIX_PATH/LD_LIBRARY_PATH for native only, plus exact run/file/start opt-in variables. No original binary/profile/parameter file is overwritten. Exec JSON records PID/start ticks before exec and the expected original argv; recheck actual `/proc/maps`/ELF hashes, domain and argv after start, not just file presence. Original debug/drain flags and OFFLINE_TEST must be absent. Exec/log files are exclusive, preventing automatic same-run retries.

4. Observe one8swindow plus the bounded drain tail. Recheck readiness/guard readback and MAVROS/safety state after starts. READBACK_UNVERIFIED is an observed diagnostic outcome, not authority to command. A failed startup is preserved and not retried; do not force READY. Stop on unexpected arming/actuation, non-grounded state, safety-monitor escalation/nonhealthy/timeout, conflicting task/actuation, unknown source/SDK/key/clock, capture corruption/loss, exceeded mandatory resource limit or unverified process identity. A startup/disconnection transient is not silently exempted from the monitor's existing limits. Use the specifically approved rollback scope on failure; no extra recovery start.
5. Validate raw files with the packaged journal tool. Default rejects early/unsealed/lost data. For a safely stopped early session, `--allow-partial` can label a sealed prefix for a scoped postmortem, without asserting a complete interval. Preserve raw files on any validator error.

```text
python3 package/tools/journal.py <run>/native.bin <run>/server.bin --output <new-analysis.json>
```

Confirm Get and Set mapping/actual API outcomes, actual pending-removal result, server callback interval and promise brackets. Events preserve record index and per-thread order; concurrent reservation order can differ from timestamp order. Take does not prove the instant DDS delivered a sample. No timeout → report a non-reproducing observation/latencies, not historical root-cause closure. Early incomplete attempts remain unknown. Do not promote original F00requirements based on diagnostic success.

## Mandatory original-component restoration

1. Identify the exact new native and MAVROS PIDs/start ticks from their exec JSON and `/proc`; stop diagnostic native first and MAVROS second. The same stop helper accepts `native-instrumented-exec.json`/`server-instrumented-exec.json` as identity records. No broad kill, reaping of unrelated zombies, reset or retry.
2. Reverify originals/backups, executable/config hashes and private original environment. Files were not overwritten: restoration is original executable/argv/environment selection. If an original temp parameter file disappeared or changed, stop and report; do not silently regenerate/repair a changed baseline. Exact restoration of missing bytes needs an explicitly reviewed rollback action using the saved originals.
3. Start original MAVROS then original native ONCE using `component.py exec --authorized --restored` with the original private snapshots. `--restored` returns exactly the saved environment: no diagnostic preload/prefix/opt-in. Each new process is another private startup epoch; do not claim the old latch state is restored.
4. Verify actual original mapped library/executable hashes, argv/config, trace/preload absence, process identities and no overlapping instances. Original native may still report STARTUP_NOT_VERIFIED; report it honestly and do not reset or repeat startup. Confirm current connected/disarmed/ON_GROUND, readiness/status observable and monitor health/escalation. If restoration is incomplete, stop all further operations and identify the condition.
5. Copy/hash only permitted raw journals, safe public provenance/logs, analysis and restoration records into RRM evidence. Exclude private full environments. Remove only this session's bindings/temporary outputs after preserving evidence; keep required original backups accessible. No push, flight, fault stimulus, truth activation or broader restart.

## Live-only checks

Fresh authenticated workflow/simulation-only identity; physical-path exclusion for selected FCU; effective configuration/parent supervision; actual loaded hashes; original and instrumented safe startup/readback; real MAVROS workload/context coverage; CPU/RSS/drain filesystem behavior/stop latency and observer effect; full-window integrity and practical rollback. Offline READY means artifacts exist and tests pass on the pinned SDK; it is not live qualification, target admission or permission to execute during R37.
