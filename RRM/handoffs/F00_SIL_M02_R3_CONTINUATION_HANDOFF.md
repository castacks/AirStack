# M02-R3 runtime continuation — one remaining execution blocker

2026-11-29 UTC; ore_proj; starting `edab1ee61c4f9ac17f8744b7f3af3d22af6a8437`. Completion is the containing local commit; no push. This is a continuation result, not a new infrastructure/governance milestone.

**Workspace access is available. Preflight stops at simulation-only physical exclusion. No ROS observation was executed.** The earlier local OSMO CLI login failure is not used as the current access blocker: Codex is already executing on the designated remote workspace and successfully read the selected Docker metadata directly. No OSMO login/API call, SSH credential transfer or Mac credential access occurred.

## Freshly checked target and evidence

PD identifies workflow `airstack-live-replan-ore-proj-one-gpu-4`, task `workspace`. Current hostname independently matches `bd3136cd8e5e432f-f0ef8a08b1784733`; current checkout matches the RRM commit. Current workflow association uses the PD's verified designation, corroborated by host/container continuity; no new OSMO service-side workflow/specification attestation is claimed.

Two bounded read-only Docker commands used the unchanged qualified m02a_owned_client.py on this host (10s metadata child deadline, stdout64KiB/stderr16KiB caps,16s outer bound). Both child and supervisor exits were0, cleanup_status PASS, no timeout/overflow/signals/retry. Exact argv/source requests, UTC/steady times, raw stdout/stderr, supervisor reports and hashes are in `RRM/evidence/F00-SIL-M02-R3-CONTINUATION/`.

| Resource | Fresh result |
|---|---|
| Robot | /airstack-robot-desktop-1; full ID389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb; image sha256:77e4cfc05630e9897b4146b50b8230bc0bd34efe9b363271e812e19dfedc5c33; running, not paused/restarting;172.31.0.3 |
| Isaac | /isaac-sim-livestream; ID8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524; image sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf; running, not paused/restarting;172.31.0.200 |
| Privilege/devices | Both Privileged=true; explicit Devices and DeviceCgroupRules null. Null mappings do not prove no device visibility under privileged mode. PD-reported /dev/bus/usb exposure was not independently refreshed or opened |
| Network | airstack_airstack_network, IDd89b6ae5eb7acd4fe49b09d8cd34e0030b54cf284e118f2734d971d8f4f6c87f; driver bridge; Internal=false; Options={}; gateway172.31.0.1/subnet172.31.0.0/24. Current peers exactly robot, Isaac and airstack-gcs-1(172.31.0.2) in returned network record |

## Exact remaining dependency

These records do not establish absence of a physical actuation path. Privileged device access/USB and shared non-internal networking/GCS remain unexcluded. A non-internal bridge is not itself proof of physical reachability: actual upstream filtering and device visibility were not established by these Docker records. Retained source allows GCS DDS control requests/action relay, but its current active routing and any external vehicle reachability are not newly measured. No physical vehicle connection or F00 defect is asserted.

Minimum closure is a scoped existing device/USB ownership inventory and actual host-network/GCS/DDS reachability/containment evidence for the exact host and containers, sufficient to verify simulation-only operation. Read-only inspection of those records may close this without changing the workload. Do not infer isolation from SITL, null device mappings or absent common serial paths; do not replace the SUT or reconfigure its network/privileges under this authorization. No separate OSMO-design-team approval or broad infrastructure campaign is requested.

Stopped before ROS topic/type inspection, subscriptions or capture because the physical-isolation prerequisite remains unverified. Observer, supervisor and R2 runbook were inspected; unchanged tooling still requires simulation_only_confirmed=true before ROS imports. Separate run-specific observation.config.json pins this target with released=false, simulation_only_confirmed=false and stop_procedure=null. These do not claim operational readiness; default-deny example is unchanged and no prepared request was executed. Current ROS sensor/type bindings, guard/state, authority and other operational entries remain unassessed at this stop point.

## Measurement and next action

ROS sessions0; telemetry0 bytes; observation start/end/duration/exit NOT APPLICABLE. Metadata command times/bytes are separately recorded in result.json and each supervisor report. SIL-02/03/selected04 remain NOT TESTED. All29 mappings retain28 in-scope NOT TESTED and one original survey exclusion; no new requirement PASS/FAIL or qualification claim. Historical startup ordering/STARTUP_DEADLINE and M01-SF01 remain OPEN; independent landing disarm/ON_GROUND, native10s/experimental180s, REC-01/source-equivalence and other qualification limitations unchanged.

Recommended next execution remains the existing single8s/4MiB R2 observer after scoped physical exclusion and remaining preflight pass. There has been no failed observation to retry. No container exec, runtime/software/configuration change, device interaction, restart, control, fault injection or flight occurred. Preserve the seven untracked M04B-2 files and stop for PD review. No push.
