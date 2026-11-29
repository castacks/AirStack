# One recommended operational decision — original-native-only recovery

**Approval requested, not granted by R39:** one simulation-only stop/start of the current original native robot_interface process, with MAVROS, Isaac/PX4 and the workflow left running. No diagnostic library/plugin activation, guard reset, parameter repair, flight or truth capture. This restores a startup opportunity, not a guaranteed READY outcome or matched timing dataset.

The current source-confirmed terminal native startup latch cannot recover merely by waiting. R39 verifies the same native27654/host133203/start157002977 and original plugin5173ece...; current MAVROS27734/host133553/start157009300 is still the original restored process. Reverify identities immediately before any approved action; these are not perpetual admission facts.

## Executable sequence after separate PD approval

1. Use the R24lightweight authenticated workflow preflight and targeted passive sampler. Require simulation-only FCU, current connected/disarmed/ON_GROUND, healthy monitor/no timeout/escalation, no conflicting active task/actuation or truth activity, unique original MAVROS/native processes, original binaries/config and intact rollback. Do not infer task authority from silent status topics. Obtain current read-only thrust_scaling type3/value1.0with explicit service/future timing; external success does not guarantee native verification. Stop on any missing mandatory evidence.
2. Extract/verify the original R37archive in a fresh private temporary prefix if needed; use its **unchanged component.py helper**, original mode only. Create fresh0700private snapshot and unique .rrm-diagnostics output directories. Snapshot the current original native using its newly verified container PID; preserve environment0600outside Git. Do not reuse R38's old PID21821as the stop target.

```text
python3 <R37prefix>/tools/component.py snapshot --role native --pid <current-native-container-PID> --state <new-private>/native.json
```

3. Start the existing bounded passive state observer. Immediately refresh safe-state admission. Stop **native only**, with exact PID/start ticks and the unchanged3sSIGINT limit:

```text
python3 <R37prefix>/tools/component.py stop --authorized --pid <current-native-container-PID> --state <new-private>/native.json
```

If this fails, stop and report. Do not resend a signal, escalate, start a duplicate, or call a still-live SIGINT-pending process restored. R39does not preauthorize a delayed recovery after such failure. MAVROS must remain untouched throughout.

4. Only after native exit is confirmed and current MAVROS/ground/monitor evidence remains valid, perform **one original native start**. The fresh snapshot supplies exact original argv/config/environment; restored mode selects no candidate prefix/preload/opt-in:

```text
python3 <R37prefix>/tools/component.py exec --authorized --restored --state <new-private>/native.json --prefix <R37prefix> --run <new-run> --anchor <current-container-monotonic-ns>
```

The required output directory is /root/AirStack/robot/ros_ws/.rrm-diagnostics/<new-run>. The prefix is only the verified helper location in restored mode. Confirm actual original plugin/executable mappings and original environment after exec. The normal original safe initializer may perform its own configured Set/Get; no manual Set or repair is permitted.

5. Collect bounded readiness/status and MAVROS/monitor evidence with the existing sampler (up to8s), recording timing, counts and provenance. Success means the observed new native episode verifies readback/READY while the concurrent safe state is valid. An external Get or interface presence is not sufficient. If native latches or READYis absent/lost, preserve the outcome and stop; no second native start/reset. Original false readiness is not authority for flight or truth recording.
6. Preserve public evidence and original hashes, leave private snapshots uncommitted, clean only owned observer/output artifacts, and commit locally without pushing. Distinguish restored files/processes from private readiness state.

This is the single immediate recovery recommendation. It requires a new PD authorization because R39prohibits all process signals and restarts. It does not solve server-side matched capture. For that, retain the exact R37package for a later already planned/authorized initialization opportunity as qualified in ACTIVATION_REVIEW.md; no extra workflow creation or live-server shutdown is requested here. Finer historical shutdown attribution still lacks thread/phase evidence and is not a reason to repeat a hazardous stop solely to reproduce it.
