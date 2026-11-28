# M04A isolated startup correction
Date started/updated: 2026-11-28 UTC. Branch ore_proj. Starting commit 243ba67f1a481c676010b6beaee35d49b40ae54b.
Status: DONE for isolated implementation and scoped validation; actual SUT qualification deferred to M04B.

PD approves only the M03 four-file dependency gate in a development copy. Native guard, protected checkout, running SUT, OSMO, images and historical records remain unchanged. No flight authority.

Implementation: DONE. Copy the complete baseline interface_bringup package under this record's development/robot/ros_ws/src/interface/ path, apply the sealed M03 patch, verify all four hashes. Keep opt-in, explicit finite positive budget, read-only discovery/subscriptions, one-shot exit callback and native guard semantics. No unrelated edits.

Test plan:
(a) Provenance: exact baseline/proposal hashes, Python compilation and package parse, protected hash inventory.
(b) Build: existing pinned local robot image, disposable network-none unprivileged-capability container, no host/SUT mounts or devices, own RRM workspace only. Build the copied package, inspect installed files, real Jazzy launch argument validation. No image build/pull or package installation.
(c) Deterministic policy/launch tests: approved M03 tests plus implementation equality; disabled mode, deadline, missing/unsafe/stale/out-of-order/type cases, repeated exit callbacks and native fail-closed reference.
(d) Isolated ROS fixtures: real subscriptions/service discovery and launch process-exit events, fake MAVROS publishers and service servers, symbolic native process only. Normal/delayed/missing/stale/unsafe/incorrect type, one-shot launch/failure withholding. Tests use explicit synthetic budgets, never a deployment budget. Bound each subprocess and retain output/exit/times. No real MAVROS/PX4/native interface processes.
(e) Qualification: record build/dependency/artifact identities, safety review, 29 unchanged original mappings plus separate startup integration test trace, SF01, deployment/rollback proposal and M04B admission plan. Remove only the owned development container after evidence capture.

Runtime validation scope is fixture integration only, never actual SUT startup qualification. Any unavailable environment or incomplete validation is reported explicitly. Stop before protected edits, deployment or SUT restart for PD review.

As-built amendment: real Jazzy import rejected M03 LogError; only isolated launch error reporting changed to get_logger(...).error plus empty actions. Initial failures retained; final26 policy +12 reference +11 ROS cases pass. See M04A_VV_REPORT.md for scope and limitations.
