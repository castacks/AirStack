# Executable single-trial package — STOP for PD execution review
2026-11-28 UTC. No valid execution release is supplied. All commands below describe later authorized work; none deployed/started the operational SUT in M04B-1.

## Mandatory entry conditions
PD must separately authorize deployment/build/staged startup and execution of one non-flight trial. Supply actual OSMO workflow ID/submitted specification revision/outer image digest and reviewed run record; exact daemon/robot/Isaac/GCS/Cosmos topology/images/source/config; physical-actuation exclusion; exclusive authority/pending-goal evidence; independent truth/ground/clock registration and resolution of R2 motion uncertainty; intervention owner/access/targets and startup health-watch responsibilities; accepted native build/transaction evidence method. Existing cached-image portability and remote local-commit delivery remain explicit checks. Do not substitute a smaller SUT or infer exclusivity from absent task statuses.

The conditional180s budget is approved only experimentally;10s native deadline remains unchanged. No M02B flight, task, ARM, SET_MODE, TAKEOFF, LAND, trajectory, cancellation, fault injection or native guard bypass/reset. PD-controlled workflow cancellation remains the intervention, with unverified latency/effect; Docker stop/pause remains unapproved contingency and direct PD terminal access is not assumed. No emergency disarm/landing guarantee is made.

## Source delivery and staging
On an authorized offline staging location, verify bundle SHA against PROVENANCE_AND_DELIVERY.json, then:

```
python3 delivery.py m04b1-source-delivery.tar.gz
python3 delivery.py m04b1-source-delivery.tar.gz --extract /root/AirStack/RRM/runtime/M04B1-payload-new
```

Destination must not exist. This default source extraction cannot launch anything, modify protected source or restart a service. In a separately approved deployment window only, the authorized executor checks all M04A base hashes and applies accepted/M04A.patch and accepted/M04B0_configuration.patch to the exact reviewed source/specification. The workflow-template patch is NOT assumed identical to the actual submitted spec: reconcile metadata first. No image/resource/credential/unrelated-code changes. No remote push/clone is assumed to deliver local commits; use the SHA-verified artifact through a separately approved transfer.

After that separate deployment approval, exact repository patch commands (not executed here) are:

```
rrm_m04b1_payload=/root/AirStack/RRM/runtime/M04B1-payload-new
git -C /root/AirStack apply --check "$rrm_m04b1_payload/accepted/M04A.patch"
git -C /root/AirStack apply --check "$rrm_m04b1_payload/accepted/M04B0_configuration.patch"
git -C /root/AirStack apply "$rrm_m04b1_payload/accepted/M04A.patch"
git -C /root/AirStack apply "$rrm_m04b1_payload/accepted/M04B0_configuration.patch"
```

The configuration patch updates the repository template, not an OSMO submitted workflow. Any actual submission/configuration action remains a separate PD action against the verified run/specification.

Keep OSMO_AIRSTACK_UP=false and AUTOLAUNCH=false throughout staging; AIRSTACK_STACK_ENTRY=f00_m04b; AIRSTACK_NO_IMAGE_BUILD=1. Do not rerun/source the workspace entrypoint or invoke autolaunch/bws. They can trigger epoch reconciliation restart/all-workspace build. The only package build after explicit PD authority is:

```
source /opt/ros/jazzy/setup.bash
cd /root/AirStack/robot/ros_ws
colcon --log-base log_m04b build --base-paths src --packages-select interface_bringup --build-base build --install-base install --symlink-install --executor sequential --cmake-args -DBUILD_TESTING=OFF
```

Record exact environment/command/logs/exits/installed source hashes and executable mode. Do not rebuild native packages or images. Verify the native executable/plugin and all unrelated source/config hashes remain unchanged. Stop if a dependency/build fails; no repair/retry is implicit. Gate requires rclpy/mavros_msgs/rcl_interfaces; launch/event observers additionally launch/launch_ros/ament_index_python, recorder nav_msgs/std_msgs/rosgraph_msgs/action_msgs/rosidl_runtime_py and its NumPy dependency. Those dependencies were exercised in the pinned development image. Diagnostic NumPy/OpenBLAS thread limits apply to the recorder process only, not F00 graph configuration.

The single-trial transition to a fresh empty topology requires separate PD stop/start authority; no script here stops the existing SUT. Use the reviewed M04B-0 staged Compose procedure with --no-build --pull never and explicit services, Isaac before robot, while autolaunch is held. Native/MAVROS must be absent before graph release. GCS/Cosmos task-dispatch behavior and any required active components need explicit review; staged autolaunch suppression alone does not prove equivalent full-active topology or exclusive authority.

## Release and execution
Fill a COPY of PD_EXECUTION_RELEASE.example.json only after the above evidence exists. It intentionally has authorize_execution=false and UNVERIFIED identity/evidence fields. No valid release is fabricated in this package. `installed_files` must list exact container-visible helper/launch/package/native executable/plugin paths and expected hashes from accepted artifacts/reviewed native identities, plus relevant config identities. Supply the reviewed native provenance, transaction evidence method and continuously staffed startup-health watch; scripts do not authenticate a PD signature or discover OSMO identity by themselves. Archive the approved release with the actual run record.

Run structure/hash checks first:

```
python3 run_trial.py PD_EXECUTION_RELEASE.json
```

This default mode performs no Docker/ROS operation. It verifies release fields/budget and local bundle hash; it does not independently certify the operational evidence references. Only after a separate execution decision:

```
python3 run_trial.py PD_EXECUTION_RELEASE.json --execute --output /root/AirStack/RRM/runtime/M04B1-one-trial-new
```

The new output directory is the host attempt lock; reuse fails. Host preflight verifies exact daemon/container/image, running staged target, AUTOLAUNCH=false/selected entry, and absence of existing robot_interface or MAVROS process. It never cancels/stops/restarts/builds. It starts one210s supervisor INSIDE the target container with a fresh child/session and a205s recorder, then waits once up to5s for readiness. Python module text is memory-delivered; only bounded diagnostic outputs are written under a unique /tmp/rrm-m04b1-* path. It explicitly sources ROS and workspace setup in bash --noprofile --norc, avoiding shell autolaunch.

The persistent launch driver verifies domain1/robot_1, selected stack, every supplied installed-file hash, fresh recorder/PID and absence of native/MAVROS. A fixed /tmp/rrm-m04b1-global-launch-consumed marker atomically prevents a second driver attempt in the same container, even with another output path; consumed on failure, never automatically cleared. It then launches the canonical desktop_bringup robot.launch.xml ONCE with passive process-start/exit/IO handlers. New gate/native namespace remains /robot_1/interface. The graph driver is detached as SUT ownership and is NEVER a child/group targeted by diagnostic cleanup. Existing native absence checks plus atomic lock protect this mechanism; they cannot prevent an unrelated external controller from racing it, so exclusive authority remains an independent entry condition.

Observe recorded gate and native sequence, current State/ExtendedState/guard status and truth/motion through the approved watch. The recorder automatically reports armed, airborne/takeoff/landing, active/pending task and unresolved nonzero estimated velocity/displacement as stop observations. It captures, but does not by itself certify, stale telemetry/provider identity/independent truth or native typed exchange. Startup health watch must enforce critical freshness/type/contradiction conditions continuously against the approved contract; missing watch/contract blocks entry. No arbitrary movement tolerance or end-to-end requirement is invented.

The collector preserves every received callback, source header/frame, middleware source/receipt/GID, independent wall/monotonic receipt and changing graph snapshots. Launch observer retains exact base64 IO chunks plus command/PID/exit identity. Thus gate JSON result/elapsed time, gate exit, one subsequent native process and native logs are independently reviewable. No parameter-service request is issued by measurement. Initial subscription discovery/missed DDS publications and native constructor numeric origin remain unmeasured unless additional evidence closes them; all-callback retention is not transport losslessness.

Collector complete data cap64MiB, launch-event cap16MiB; record size cap128KiB; supervisor stdout64KiB/stderr16KiB. Before-ready capture failure withholds release. Post-release capture failure/unsafe observation ends diagnostic collection with a nonzero child result and requires PD stop/review; it does NOT kill or command the SUT. Launch observer errors are latched in observer-error.json without propagating shutdown into LaunchService. The SUT remains under the PD operational plan. Filesystem failure may prevent the marker itself; missing/error output and supervisor exit are then invalid evidence, never a success.

## Stop, harvest and score
Stop for any unresolved prerequisite, contradictory/unknown identity, armed/unsafe state, unexpected motion, active competing authority, stale critical telemetry, capture/output/storage/coverage failure or failed client cleanup. No automatic retry or budget extension. PD alone executes any separately approved workflow intervention. Interrupted observation is INVALID/INCONCLUSIVE, even if the diagnostic child is reaped. The 210s supervisor TERM/KILL/reap method is diagnostic containment, not emergency SUT shutdown; host connection loss is not proof of remote cancellation. If the outer214s client bound expires, CLEANUP_UNVERIFIED is written and PD review is mandatory; no SUT process is signalled.

After collection, require positive supervisor child wait/reap/proc/group-absence evidence AND child_returncode=0. A parent exit0 alone means cleanup passed, not capture/vehicle success. Harvest the unique remote diagnostic directory, full bounded bootstrap/Isaac/PX4/ROS logs and process/image/config identities under separately authorized read-only commands; every command/time/exit/byte count/hash is retained. Use explicit bounded extraction, do not tail away startup or silently truncate. The tool prints the exact remote directory and never deletes it. Remote harvest/storage and actual target orchestration are not exercised by offline fixtures; incomplete retrieval blocks scoring.

PASS engineering sequencing requires complete admitted window, verified identities/args and correct safe dependencies before gate exit0, exactly one native start afterward, approved native transaction evidence, unchanged native checks and fresh independently supported safe current state. FAIL integration invariant means native before gate success, duplicate interface, unsafe admission or altered guard; stop. Healthy deadline withholding when dependencies are absent is correct rejection: nominal readiness NOT ACHIEVED, underlying environment/requirement assessment BLOCKED/INCONCLUSIVE rather than automatically FAIL. Missing native build/transaction/clock/truth/authority evidence remains INCONCLUSIVE. No frozen29 requirement/system acceptance, historical equivalence, SF01 closure or flight authority follows from this trial alone.

Rollback needs a separate PD decision: preserve failed evidence; restore original four-file source/package and original stack/workflow configuration from verified snapshot, remove dedicated entry, target-build only approved package, verify native hashes. A live rollback may require a newly authorized stop/start; none is automated here. Legacy ordering can reproduce STARTUP_DEADLINE. Never reset failed guard/force ready/retry in place.
