# M02-R38 handoff

**STOPPED BEFORE INSTRUMENTATION ACTIVATION.** Exact R37package/SDK/target/backups passed preflight. During the one authorized shutdown, original MAVROS exceeded the3sSIGINT stop allowance; the monitor reported receipt_wall_timeout before the helper failed. MAVROS later exited cleanly about6.160safter stop-attempt entry.0instrumented starts/0matched requests: historical250mstimeout mechanism remains unresolved.

Original binaries/config/argv/environments and availability were restored, once per component. Current native133203/container27654 maps original5173ece...; MAVROS133553/container27734 is originalf9169b41.... Final17callbacks/0.928s: connected/disarmed/ON_GROUND, monitorhealthy/no escalation; nativefalse/STARTUP_DEADLINE. Do not reset or restart it. Simulator/PX4 unchanged. No diagnostic retry, signal escalation, parameter repair, flight, truth activation or push.

The initial restoration marker was premature: SIGINT-pending MAVROS was mistaken for a restored process, and native restarted before server availability. First original MAVROS restoration was subsequently completed after exit verification; native was not restarted again. Raw evidence preserves this defect. Nine offline restoration-policy regressions PASS; no runtime correction applied.

See engineering/F00-SIL-M02-R38/FINDINGS.md and evidence/F00-SIL-M02-R38/result-summary.json, shutdown-timeline.csv, runtime/concurrent-safety.jsonl, final-restored-state.stdout.txt. Observer requested shutdown raised ExternalShutdownException; raw stream is partial, not lossless. Binary restoration does not restore private latch state or prove safety through the telemetry gap.

Next: review shutdown/rollback ordering and the demonstrated monitor-interruption incompatibility before requesting another single live session. Increasing the3sstop wait alone would still cross the monitor stop condition. No250msdeadline/watchdog relaxation is justified. Original29mappings/M01-SF01/history preserved;0PASS/0FAIL/28incomplete/1exclusion. Roadmap edit unchanged/unstaged. Local commit only.
