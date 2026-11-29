# M02-R6 — callback correction and separate-repeat readiness

2026-11-29 UTC; ore_proj; starting `90c8cd9566ecd7fb887ed6da670fc6a1dcb40134`. **Correction verified offline; repeat package READY FOR PD REVIEW, live repeat NOT AUTHORIZED.** No ROS client, telemetry capture, container exec, vehicle/control request or workflow/lifecycle action executed in R6. Two scoped read-only metadata reads verified the existing target after offline tests. No operational F00 software changed.

## Minimal correction — M02R5-VT01

`RRM/scripts/f00_sil_observer.py` now calls `callback_metadata(info)` to normalize a dictionary with `.get()` or an attribute object with `getattr()`. Existing output keys publisher_gid_hex, middleware_source_ns and middleware_received_ns remain. Publisher bytes are retained as hex, source/receive timestamps as exact integer nanoseconds when supplied; zero is retained as zero, not interpreted as missing. Missing/None optional timestamps become JSON null and are named in metadata_unavailable. No wall clock, source stamp or guessed timestamp substitutes for missing middleware data.

Missing/None publisher identity raises PUBLISHER_GID_MISSING. Unsupported representation, empty/all-zero identity, invalid byte values or excessive length raises PUBLISHER_GID_MALFORMED before a message record is written. Supported GID forms are bytes, bytearray, memoryview, list or tuple of byte integers, bounded to64 bytes. This is evidence validation, not a claim of publisher authentication or a new F00 requirement. Malformed optional timestamps (non-integer/Boolean/outside signed64 range) fail explicitly. No GID is fabricated or inferred from endpoint discovery.

Only this helper and the callback metadata expression changed in observer implementation. Existing default-deny checks, all safety-stop branches, selected topics/types, exact discovery logic, QoS, sensor/TF bounds, output file exclusivity,8s/4MiB limits and exception/cleanup structure remain. The unchanged supervisor still owns only its child group,12s child bound, TERM/grace/KILL/reap/proc/group checks, stdout64KiB/stderr16KiB; runbook outer transport16s. Session preparer/evaluator and historical Records writer are unchanged. No guard reset, control API, operational parameter or native source change.

## Offline verification

| Suite | Result / scope |
|---|---|
| RRM/tests/test_f00_sil_session.py |24 tests PASS. Dictionary/object callbacks both produce message and end records; GID/timestamps preserved; missing optional stamps explicit; missing/malformed GIDs and stamps rejected. Dictionary unsafe-state callback is recorded then stops with child10. Per-record and cumulative4MiB output bounds, TF/header bounds, default denial, source preparation/hashes, missing/tampered evidence and unchanged safety tests pass |
| RRM/tests/test_m02a_owned_client.py |7 tests PASS. Unchanged supervisor tested using only disposable local Python children/sentinel: normal completion, child1 with cleanup PASS, timeout→TERM/KILL, interruption, output overflow, simulated final group-check failure, invalid deadline. Every real diagnostic child reaped; sentinel unaffected until its own test cleanup. No ROS/container fixture or SUT PID selected |
| Prepared source | Compiles, embeds exact corrected observer and unchanged writer, remains within64KiB source/128KiB input bounds. Execution of its denied default configuration stops before ROS import/output creation. Does not run on the SUT |

Exact argv, times, exit codes and tested source hashes in `../../evidence/F00-SIL-M02-R6/{observer-tests,supervisor-tests}.command.json`, raw output alongside.31 tests total. These tests verify tooling behavior, not actual F00 interfaces or a completed Jazzy runtime capture. The R5 traceback established dictionary representation but did not retain its complete metadata contents; a live repeat could still reveal missing/malformed fields and must fail explicitly rather than manufacture evidence. The old R5 expected-failure reproduction is historical and unchanged; R6 tests supersede it for corrected source, not by rewriting R5 results.

## Original failed observation — immutable disposition

R5 evidence remains at `../../evidence/F00-SIL-M02-R5/`, byte-for-byte unchanged and hash-checked. Child exit1; diagnostic cleanup PASS;1879 recorder bytes;2 initialization records and0 telemetry messages. SIL-02 partial interface discovery only; SIL-03/04 NOT TESTED. No F00 requirement PASS or F00 software defect established. M02R5-VT01 is corrected in RRM tooling offline, not yet demonstrated repaired on the actual runtime.

`/clock` and selected raw-lidar publishers absent in the prior1s discovery are limited observations, not confirmed F00 defects or a reason to restart/reconfigure. No new ROS discovery is performed under R6. Camera/TF and expected MAVROS/odom/guard types were prior observed endpoint metadata, not current message measurements. The eventual repeat must retain missing channels and distinguish capture health from evidence completeness.

## Current target and exact repeat package

After offline tests, read-only Docker inspect and selected /proc metadata confirmed hostname bd3136cd8e5e432f-f0ef8a08b1784733, robot389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb and Isaac8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 running/unpaused/not restarting with unchanged images. MAVROS66505/native66506/Isaac38162/PX4 SITL67413 remain, selected FCU URL udp://:14541@172.31.0.200:14581, domain1/robot_1/Jazzy. No physical-FC device descriptor observed in selected processes; no universal privileged-device/network exclusion asserted. Workflow airstack-live-replan-ore-proj-one-gpu-4/task workspace is PD-designated, corroborated by host/container continuity, not a new authenticated OSMO service record. Current launch inputs are not immutable proof of every effective in-memory parameter. Evidence is in repeat-target.* and repeat-simulation-path.*; no broad containment investigation.

Fresh proposed run ID: `airstack-live-replan-ore-proj-one-gpu-4:M02-R6-repeat-20261129T003221Z`. Config: evidence/F00-SIL-M02-R6/repeat.config.json; source/request/manifest: prepared-repeat/. New unique remote output `/tmp/rrm-f00-M02-R6-repeat-20261129T003221Z` is not created. Local preparation/evidence directory is separate from R5.

**Repeat config stays released=false, simulation_only_confirmed=false, stop_procedure=null.** R5's release and operator-availability answer are not reused. repeat-package-identity.json pins corrected observer, packaged source, exact request, supervisor/writer and manifest hashes. Source parent commit plus new file hashes identifies pre-commit code; the parent alone is not falsely presented as containing the correction. No corrected package was executed on the SUT. Prepared-source inclusion/hash checks prove which code is proposed, not which code has run.

## Concrete PD release requested — one independent repeat

For the named existing target and fresh run ID above, separately authorize exactly one8s/4MiB read-only observation after reviewing this correction/results. Reconfirm that the PD is currently available with cancellation access for this exact workflow, and approve the selected simulation scope, no-known-physical-actuation basis, owned-client termination, unique diagnostic output and bounded harvest. No prior availability is assumed current. No stop procedure is executed/tested as part of preparation or observation.

On that future release, revalidate current target continuity and exact hashes before use; changed identity requires review, no replacement SUT. Bind only the new approved config fields, regenerate a final request/manifest (config changes necessarily change source/request hashes), archive its corrected observer hash, and compare the future supervisor child_source_sha256 to that final manifest. Use the existing R2 bounded transport/runbook, including diagnostic-only thread limits from R5, rather than a launch/deployment driver. Source correction must match this reviewed candidate. No service/parameter/control requests or lifecycle actions are permitted.

The future single attempt stops on unsafe/unknown-landed/disconnected state, unresolved motion, active task/safety fault, malformed metadata, timeout/output/capture/cleanup failure. No automatic retry. Preserve any partial file/traceback and evaluate offline; a nonzero child with cleanup PASS is not a cleanup failure. PD alone decides any workflow intervention, whose disarm/latency effects are not inferred. If repeat authorization or intervention confirmation is absent, do not execute.

## Requirements and qualification disposition

All29 original mappings remain unchanged:28 in-scope NOT TESTED, one survey OUT_OF_SCOPE. Tooling regression success cannot close SIL-02/03/04 or claim REC-01/zero-loss/independent qualification. M01-SF01 remains OPEN (future fresh independent disarm/ON_GROUND evidence, not landing result alone), startup-ordering finding remains OPEN, native10s and isolated experimental180s unchanged. Protected/history/frozen-equivalence/source-build/truth limits preserved. Next executable test is the same separately released bounded observation, not flight or a new infrastructure milestone. Stop for PD review after local commit; no push.
