# M02-R5 — single runtime observation attempted, capture failed

2026-11-29 UTC; ore_proj; starting ae8c23276c050ca9096e46c90d027f005dd28385. Exact times/status/hashes: ../../evidence/F00-SIL-M02-R5/. One capture attempted, no retry. This is actual runtime execution and a confirmed verification-tool defect, not completed SIL validation.

## Essential release review and execution

PD-designated workflow airstack-live-replan-ore-proj-one-gpu-4/task workspace; direct hostname bd3136cd8e5e432f-f0ef8a08b1784733 matches. One current container inspect verifies robot389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb and Isaac8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 running, unpaused, images unchanged, Isaac172.31.0.200. Target workflow association uses the PD's verified designation plus current host/container continuity; no OSMO API/credential attempt or fresh submitted-spec attestation.

Selected process inspection verifies MAVROS PID66505 current launch-input fcu_url udp://:14541@172.31.0.200:14581, empty gcs_url, target2, Jazzy/domain1/robot_1; native66506; Isaac38162 single-PX4 script; PX4 PID67413 px4_sitl_default instance1. Selected MAVROS/native/PX4 have no observed physical FC device descriptor; PX4 terminal /dev/pts/1 is not a serial FC. Isaac device descriptors are GPU/shared memory/terminal. No device node opened. This supports the selected simulation transport and absence of known physical actuation in the observed chain; universal privileged-device/network isolation is explicitly NOT asserted. Prior exposure findings are preserved, not erased. Under the R5 essential release scope, the intentionally enabled Foxglove visualization was not treated as a new material blocker or an unauthorized client merely because a connection exists.

The observer, Records writer, supervisor and runbook bytes match reviewed R2 commit e460e19be7e4adaffbae11aad1bb3591c8c2fe0a; hashes in reviewed-tools.json. No control/client/publish or broad graph API appears in the observer. Run-specific config is separate from untouched default-deny example. PD explicitly answered **“PD available with workflow cancellation access”** for this session. Config records exact workflow and operator intervention reference. Codex would terminate only its owned diagnostic; no cancellation/stop demonstration or immediate-disarm guarantee claimed.

One bounded1s named-topic endpoint preflight ran in exact robot/domain using reviewed supervisor12s, outer16s, no subscriptions/control clients. It exited0 with cleanup PASS. Then one8s maximum/4MiB maximum recorder request was prepared and admitted for the selected SITL scope. The flags record this claim-specific release, not universal hardware/network isolation. Remote unique /tmp output was created by the diagnostic only. Thread counts were bounded in diagnostic environment only. No default/source/operational configuration modification.

## Runtime result and evidence

Capture child exited1 after an AttributeError on its first callback: **'dict' object has no attribute 'publisher_gid'**. The qualified supervisor elapsed0.6383134268689901s, returned0 with cleanup PASS, child_reaped/proc_absent/owned_group_absent true, no timeout/overflow/signals. Transport and recorder start/end domains are recorded in result-summary.json; supervisor duration is not a completed8s observation. The first/last retained record span is merely recorder initialization, not message coverage.

One bounded docker cp harvested exactly telemetry.jsonl after positive cleanup verification, despite nonzero child exit, to preserve partial evidence as required.1879 bytes: capture_start and observer_identity only; **zero message records**, no observation_end/graph. Harvest succeeded; no container-file removal. Raw stderr traceback, parent/base64 streams, request/source/manifest, timestamps/codes, partial file and hashes retained. No second attempt, restart, repair, control request or workflow action.

Offline f00_sil_session.evaluate returns BLOCKED with incomplete capture/missing graph. Its combined CLIENT_EXIT_OR_CLEANUP_UNVERIFIED flag is triggered by child exit1; independent supervisor evidence positively verifies cleanup. Do not report a cleanup failure that did not occur.

## SIL-02/03/04 evidence assessment

| Test / contract | Actual evidence | Verdict and limitation |
|---|---|---|
| SIL-02 interface types | Current endpoint metadata advertises expected mavros_msgs State/ExtendedState, nav_msgs Odometry, Bool actuation_ready, String actuation_status, sensor_msgs Image and tf2_msgs TFMessage. No conflicting type observed | Partial discovery only. GIDs/nodes/namespaces retained. MAVROS connected/armed values NOT MEASURED; service discovery inside failed recorder not reached. No service invoked, no functional or requirement PASS |
| SIL-03 clocks/sensors/TF | Camera and TF endpoints discovered; no /clock or raw-lidar publisher observed in1s. Configured exact topic names retained, not substituted | Missing discovery evidence is not proof topics never publish. No source timestamps/header frames/TF transforms/clock progression recorded. No independent truth or timing acceptance; NOT TESTED |
| SIL-04 state/safety | No stored State/ExtendedState/guard/odom/task/monitor message | Armed/landed/motion/readiness/authority and fail-closed behavior NOT TESTED. No inference from historical state or visible guard topic |
| Original requirements |29 original mappings/criteria unchanged; R5 assessment adds support/limitations |28 NOT TESTED, one survey OUT_OF_SCOPE. No original PASS/FAIL or qualification. No F00 defect established by this tooling failure |

## M02R5-VT01 — confirmed RRM observer metadata compatibility defect

f00_sil_observer.py callback directly uses bytes(info.publisher_gid), then getattr(info,...timestamp...). This live Jazzy callback supplied info as a dict; attribute access raises before writer.put stores the first message. Runtime traceback identifies the exact failing expression, but does not retain the dictionary's keys/content, so their completeness is not asserted. An offline fake-ROS regression now passes by reproducing exactly this failure and the two-record partial output with unchanged source.

The prior fake fixture supplies SimpleNamespace metadata, which concealed this incompatible runtime shape. Proposed smallest correction: normalize dictionary and attribute-object metadata once, preserve publisher GID plus source/received timestamps, validate supported values, fail explicitly on malformed/missing required GID rather than inventing it. Add deterministic coverage for both representations, missing/malformed metadata, safety-stop after successful writing and preservation of byte/control/cleanup bounds. No correction is applied here, and no runtime repeat is bundled into its proposal. Error-path failure recording may be considered only as needed to preserve the original exception and not mask disk/output failures.

Recommended next executable test: after that minimal RRM-only correction/offline regression and PD review, one separately authorized repeat of the same8s/4MiB existing-SUT observation. Keep missing clock/lidar explicitly reported; do not restart/reconfigure to create data. No flight/full startup/parameter test. M01-SF01 and historical startup finding remain OPEN; native10s/experimental180s, REC-01/zero-loss/source-build/frozen equivalence/independent V&V limitations unchanged. Stop after local commit for PD review; no push.
