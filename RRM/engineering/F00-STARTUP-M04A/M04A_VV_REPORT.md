# M04A isolated development verification
2026-11-28 UTC; ore_proj; base 243ba67f1a481c676010b6beaee35d49b40ae54b. Author Codex.

**Disposition: PASS for isolated implementation/build/fixture validation; BLOCKED for deployment or actual-SUT qualification pending PD review. M02B flight unauthorized.** No actual-SUT current-state claim is made.

## Implementation and discovered defect
The complete baseline interface_bringup package was copied into `development/robot/ros_ws/src/interface/interface_bringup`. The sealed M03 patch was applied there successfully; APPLICATION.json verifies all four approved hashes before further work. Only those four files differ from the baseline package. Nothing was applied to the protected checkout.

The first real Jazzy import failed: M03 imported nonexistent `launch.actions.LogError`. The M03 symbolic launch double had supplied that nonexistent API, so its tests could not detect this compatibility defect. Both initial launch-validation and fixture failure logs are retained. This is an integration defect in the proposal, not a vehicle/guard requirement failure.

The sole amendment replaces that action with Jazzy's `launch.logging.get_logger('launch.user').error(...)` in the existing failure callback, then returns no launch actions. Logging severity, one-shot failure withholding and all success/disabled semantics are preserved. Native guard and helper policy are unchanged. `M04A_REVIEW_CORRECTION.patch` is the exact final four-target patch against the baseline, round-trip applied to a temporary RRM-only tree and hash-compared. It includes the logging amendment for PD review. M03 evidence/proposal remains sealed.

## Results
Evidence paths below are relative to `RRM/evidence/F00-STARTUP-M04A/`.

| Gate | Status | Evidence / practical limit |
|---|---|---|
| Four approved targets applied in isolation | PASS | APPLICATION.json; BUILD_MANIFEST.json; final patch round trip |
| Python syntax and package XML parse | PASS | launch-package-validation-final.log; two Python files; catkin_pkg parser |
| Actual Jazzy launch import/argument description | PASS | launch-package-validation-final.log; real ros2 launch --show-args; no operational nodes launched |
| Package build/install | PASS | build-final.json/.log; colcon/ament CMake; helper executable and installed hashes checked; BUILD_TESTING=OFF |
| Deterministic tests against implemented copy | PASS | policy-tests-final.log: 26 tests, including historical timeline/patch checks; test double updated only in new M04A wrapper for the real error-logging API |
| Unchanged native fail-closed reference | PASS | native-reference-tests.log: 12 tests; source-derived Python model, not compiled native guard execution |
| Real ROS fixtures / launch event integration | PASS | ROS_FIXTURE_SUMMARY.json; 11 case logs; installed helper process, real DDS and OnProcessExit, symbolic native process |
| One-shot launch and failure withholding | PASS | Normal/delayed: gate exit0, one sentinel each; all nine negatives: exit2, zero sentinels; deterministic duplicate success/error/signal callbacks cannot relaunch |
| Helper read-only behavior / native invariants | PASS within source and fixture scope | SAFETY_INVARIANTS.md; zero service callbacks in every fixture; protected integrity record |
| Actual native transaction, loaded SUT correspondence and startup success | BLOCKED | No native interface/PX4/MAVROS operational process executed; M04B authorization and identity/parameter evidence required |
| Runtime budget and end-to-end contract | BLOCKED | No approved runtime budget; test3s and historical synthetic60s are stimuli only |
| Full-stack launch/lint/system acceptance | INCONCLUSIVE / not claimed | Only gate/handler admitted in fixture launch; no package lint suite, native binary test or full-stack execution |

The eleven fixtures are normal, delayed, missing State, missing ExtendedState, missing parameter service, stale receipts, armed, IN_AIR, wrong service type, wrong State DDS type, and disconnected. Delayed services and messages become eligible after a fixture-controlled1s wait. Stale fixture publishes for0.25s then stops; services appear after1s, beyond the policy's existing500ms receipt freshness. Wrong service type fails with SERVICE_TYPE_MISMATCH; wrong topic type cannot supply a correctly typed observation and expires. Missing/stale/disconnected cases expire at the explicit synthetic3s budget. Policy tests separately cover exact-boundary deadlines, out-of-order and repeated events, unknown landed state, invalid budgets, unsupported simple sim, legacy default, handoff loss/unsafe state and terminal native failure. Source header times are not used by this gate; fixture headers are unset. These results do not validate source-header freshness or SUT clock/truth registration.

## Containment and cleanup
Owned development container `5fcf23b35e813d628032e09d20f6a5c62e90958d95ab3df081137d75b0390328` used the existing pinned image without building/pulling it. Entrypoint was bash --noprofile --norc with sleep, bypassing operational startup. Network mode none, domain230 (SUT domain1), localhost-only DDS, private PID/IPC/network namespaces, runc, all capabilities dropped, no-new-privileges, read-only root, bounded tmpfs, no device requests/GPU/host Docker socket, 2CPU/2GiB/256PID limits. Existing image NVIDIA_VISIBLE_DEVICES=all is inert under runc with no NVIDIA device mounts or device requests; observed /dev had no GPU or physical actuation devices. Interface metadata included loopback and inactive tunl0 with an empty route table. The optional `ip` utility was absent; /proc/net and Docker inspect supplied containment evidence instead. No environment installation was performed.

Only host RRM was bind mounted read/write; this exposes historical RRM records to the diagnostic container but no operational workspace or SUT mounts. Commands wrote only M04A evidence/build outputs and new development-copy bytecode caches; protected and tracked historical file comparisons verify preservation. This is containment for these development fixtures, not a qualified emergency-stop arrangement. Future reproduction should narrow write access to M04A evidence only.

Each fixture process is bounded15s, whole fixture command150s with TERM/KILL grace2s; normal completion joined every fixture thread and all gate/sentinel processes exited. No timeout or cleanup failure occurred. Final owned-container process listing showed only sleep and inspection ps; the exact owned container was removed, exit0. No running SUT container was stopped/restarted or queried through ROS. No OSMO, compute-pool or Docker-image configuration changed.

## Requirements and recommendation
M04A_REQUIREMENTS_TRACEABILITY.csv preserves all29 previous rows and all prior cells, adding scoped M04A evidence columns. No frozen requirement is newly passed or failed. STARTUP_INTEGRATION_TRACE.csv names proposed integration behavior separately from original requirements. M04A_VV_ISSUES.csv carries every previous issue, including M01-SF01 unchanged, and records current dispositions in added fields.

Ready for PD review of the final patch and a bounded non-flight M04B startup-validation proposal. Not ready to execute M04B or M02B. Remaining gates include approved dependency budget/contract, exact image/package/loaded native binary equivalence, explicit fresh-start authority, intervention/containment/evidence readiness, actual native parameter transaction and guard result, authority exclusivity, unresolved odometry versus truth, and clock/truth measurement registration. Workflow cancellation remains the PD intervention with unverified latency/effects; Docker pause/stop remains an unapproved contingency. A successful dependency gate is not native actuation readiness or system acceptance.
