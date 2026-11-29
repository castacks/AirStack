# M02-R8 — optional publisher identity correction

2026-11-29 UTC; ore_proj; starting b18791b9ad942093979269b34bcf7d0a35cf2bcc. **READY FOR SEPARATE PD RELEASE after offline validation; no live repeat authorized/executed.** Valid messages now reach the bounded recorder without a per-callback publisher GID. Operational F00 software, supervisor, runbook, writer and session preparer/evaluator are unchanged.

## Actual API contract and root cause

Read-only installed files under `/proc/37776/root/opt/ros/jazzy` report rclpy7.1.13. Its subscription callback setter chooses MessageOnly or WithMessageInfo by callback arity; this label does not promise a C++-style MessageInfo object. Installed Executor._take_subscription gets `sub.handle.take_message(...)` and passes the returned pair directly to a two-argument callback. No wrapper adds publisher identity.

Versioned official binding [rclpy7.1.13 subscription.cpp](https://github.com/ros2/rclpy/blob/7.1.13/rclpy/src/rclpy/subscription.cpp) constructs a tuple of the converted message and a Python dictionary with source_timestamp, received_timestamp, publication_sequence_number and reception_sequence_number. It does **not** include publisher_gid. Unsupported sequence numbers may be None; the observer does not promote them to timestamp or identity evidence. Fetch URL/status/time/full-source hash and derived fields recorded in callback-contract.json; installed Python/version source hashes and exact extracted executor function retained. Official tag matches installed package version but is not a compiled C++ source attestation.

R5 directly observed AttributeError because the second callback value was a dict, not an attribute object. R7's exact traceback shows the corrected normalizer reached PUBLISHER_GID_MISSING, which means the expected field was absent or None. Neither run stored the complete callback object/keys/values or triggering message. Therefore exact R7 field values/type cannot be retrospectively recovered or asserted. The four-key dictionary is an API-grounded offline reproduction consistent with both failures, not reconstructed raw R7 telemetry. This distinction prevents invented evidence while explaining the source defect: RRM required optional metadata absent from the matching binding contract.

An offline test executes the exact extracted installed executor method with a fake take_message handle, observing unchanged dictionary/payload identity reaching the corrected normalizer. It imports no actual rclpy and creates no ROS participant; no DDS or live callback probe was needed. Installed Python method provenance is hash/line recorded. Real callback runtime validation remains for the separate repeat.

## Corrected metadata handling and preserved safety

Only callback_metadata() implementation changes. Dict `.get()` and object `getattr()` remain supported. Valid bounded byte identity is preserved in publisher_gid_hex with publisher_gid_status AVAILABLE and reason null. Missing/None, empty, all-zero or malformed optional GID yields publisher_gid_hex null, status UNAVAILABLE and reason missing_or_null/empty/all_zero/malformed. Reasons are bounded literal strings; no identity is fabricated, substituted from graph discovery or implicitly attributed to a publisher.

Valid integer source/receive timestamps are retained exactly, including0; absent/None timestamps remain null with explicit issues. Malformed optional timestamp representations become null/metadata_issues=malformed instead of blocking valid payload. No current wall receipt/header stamp replaces unavailable middleware fields; recorded receipt wall/steady clocks remain independent. metadata_unavailable enumerates GID/timestamps unavailable for any reason; metadata_issues maps each reason. Full sequence fields are not newly recorded by this scoped change.

Missing optional diagnostics cannot suppress a valid message. Conversely no exception around payload conversion, bounded serialization, frame/safety/state validation, stop checks, output writer or cleanup was relaxed. Malformed payload keys/nonfinite JSON still raise, armed/non-ground/active-goal/fault/motion conditions still stop, and record/discovery/TF/output/default-deny limits remain. Existing source function comparisons confirm validate/payload/unsafe/graph unchanged. No required F00 safety evidence or acceptance criterion is reclassified optional by treating callback publisher identity as optional diagnostic metadata.

## Regression results

| Suite | Result and evidence scope |
|---|---|
| Observer/session |27 tests PASS: dictionary/object valid identity/timestamps, absent/empty/all-zero/malformed GIDs record valid messages with null+reason; actual four-key Jazzy contract reaches recorder; missing/malformed optional stamps explicit; missing GID still preserves armed/airborne/safety/task stops, malformed payload errors and output-bound failures. Prior default-deny/preparation/evaluator/TF/frame/motion/cumulative4MiB tests retained |
| Installed executor contract |1 test PASS: exact extracted installed method passes payload/dict unchanged from fake handle, no GID invented; timestamps preserved |
| Unchanged supervisor |7 tests PASS: own disposable non-ROS Python children/sentinel only; normal/error/timeout escalation/interruption/overflow/failed-check/invalid-deadline cases |

35 offline tests; exact argv/times/exit/source hashes and raw outputs in `../../evidence/F00-SIL-M02-R8/`. No real ROS node/subscription/graph or observation retry. Tests do not verify F00 performance, current state, DDS losslessness or system acceptance. R5/R7 expected-failure test/results are historical, preserved; current regressions test corrected behavior rather than rewriting those records.

## Historical diagnostic assessments unchanged

| Observation | Preserved outcome |
|---|---|
| M02-R5 | Child1, cleanupPASS,1879 bytes,0 telemetry messages; partial SIL-02 endpoint discovery only, SIL-03/04 NOT TESTED; attribute assumption failure |
| M02-R7 | Child1, cleanupPASS,1976 bytes,0 telemetry messages; no R7 SIL-02/03/04 message/graph validation; mandatory-GID tooling rejection |

Both raw trees and historical source/manifests/results remain byte-identical to baseline. Neither establishes a F00 software defect or original requirement PASS/FAIL. Prior limited absence of /clock/raw-lidar publishers is not a confirmed F00 defect. Do not silently turn an unknown callback GID into a verified configuration identity; use independently recorded run/container/source association with its claim limits.

## New package and exact next release

Fresh run-specific config and prepared source/request are under evidence/F00-SIL-M02-R8; repeat-package-identity.json pins corrected observer, child source, request, unchanged supervisor/writer hashes and unique run ID. Package compiles within64KiB source/128KiB input bounds and embeds the corrected source. Its false release/simulation flags and null stop_procedure refuse before actual rclpy import/output creation. This is preparation, not deployment or current target admission.

Request a separate PD release for exactly one8s/4MiB read-only observation on the existing designated workflow airstack-live-replan-ore-proj-one-gpu-4/robot_1/domain1, with current intervention availability, fresh target/selected SITL checks, final approved config and output/harvest scope. The R7 release is consumed. At that later release re-prepare the final request (configuration changes alter source/request hashes), match corrected source SHA to this tested implementation, then match supervisor child_source_sha256 with final manifest after the one attempt. No automatic retry, extra schema probe, control service/parameter/flight command, restart or SUT change.

Ready for that release review; not a claim all later current-state/sensor/stop/physical-path entries already pass. Missing message channels/identity remain explicit in the next capture; its completeness, functional behavior and requirement verification must be assessed separately. Original29 mappings/criteria and M01-SF01/open startup/native10s/experimental180s/frozen-source/truth/REC-01/independent qualification limits preserved. Stop after local commit; no push.
