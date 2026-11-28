# First F00 SIL observation — executable runbook, release required

2026-11-28 UTC. **Do not execute live steps under M02-R2.** This procedure is for one existing, designated single-robot workspace after PD release. It does not launch or alter the selected YAML. New startup/SIL-01 full sequence, flight, HIL and physical tests remain separate decisions.

## Offline preparation (authorized now)

The actual PD-supplied selected content is RRM/inputs/osmo/airstack-live-replan-ore-proj-one-gpu.yaml. No further Mac-local files are directly referenced. For exact bytes/submit reproducibility request only original YAML hash/file and any submit-time overrides, not a checkout synchronization or credentials. Input README states limits. YAML/parser/service validation is outstanding because local Python lacks PyYAML; do not treat textual review as submitted-schema admission.

```bash
python3 -B -m unittest discover -s RRM/tests -p test_f00_sil_session.py -v
python3 -B RRM/scripts/f00_sil_session.py prepare \
  --config RRM/engineering/F00-SIL-M02-R2/observation.config.json \
  --out /tmp/f00-sil-prepared-UNIQUE
```

Use a fresh output path. prepare does not run ROS, Docker, OSMO or the source it writes. Committed example config deliberately denies execution; the generated source fails before ROS import. R2 evidence/prepared is the offline generated example, not an approved run or an execution script. Preserve it. After approval create a separate run-local config with release and physical-exclusion confirmations, actual unique run ID, PD/operator and stop-procedure reference, exact full robot container ID and output directory. Prebound source-derived lidar/left-image and /tf,/tf_static must be confirmed for that target; remove unsupported optional selections explicitly before re-preparation, never expand discovery live. Missing channels will be reported, not synthesized.

## Entry and release checklist

- PD designates the actual workflow/task/attempt using this selected single-GPU specification or records exact differences. Capture actual run ID, submit overrides, resolved outer image and exact checkout/submodule revision; local YAML hash alone is not a run record. No historical R4/R5C recovery is required to perform prospective characterization; historical equivalence remains unclaimed.
- Verify authorized workspace/executor access and current exact robot/Isaac/GCS images/identities without ROS. Obtain approved metadata export or separately authorize bounded one-shot daemon/container identity queries; R2 does not authorize them. Needed fields are daemon ID/context, full container/image IDs, running process/executable/plugin identities, ROS domain1/robot_1 and chosen simulator vehicle. No silent substitution of old M02 IDs. Do not dump secret-bearing environment values.
- Verify actual device/network/MAVLink/DDS/controller configuration is simulation-only and no competing authority/pending dispatch exists. Privileged mode and the historical bridge routes do not prove that condition. PD supplies/reviews scoped ownership and physical-exclusion evidence; no requirement for approval from OSMO's designers is invented.
- PD available for exact workflow-level intervention, with access, activation/affected-resource scope, evidence egress and completion checks reviewed. Do not assume cancellation latency, vehicle disarm, safe landing or direct PD Docker access. Client reaping is separate from SUT stop. Do not demonstrate intervention under this runbook's read-only release.
- Explicitly approve one8s existing-SUT observation,16s maximum transport and20s total live-client envelope, owned-child cleanup, unique diagnostic output and bounded harvest. Also approve initial current-state acquisition after non-state entries; do not require an unauthorized ROS query to satisfy entry. Any remaining prerequisite blocks execution.
- Record final source/request/supervisor hashes and runtime identity; ensure payload input<=128KiB and source<=64KiB (prepare checks this). Authorize minimum package delivery: prepared request and unchanged supervisor plus writer embedded in request. They can be delivered to an approved diagnostic directory without deploying packages/images or modifying operational source. Local commits are not automatically available to the remote branch clone; user decides push or separate bounded transfer, not this task.

## Single proposed runtime test (NOT executed)

Transport executes on the approved workspace/executor with access to the selected inner daemon; it runs only the diagnostic inside the exact robot container. The observer uses installed ROS types in that robot; no install/build, container restart, new native interface, services, parameters or task goals. No generic trial runner is invoked.

After PD approval bind ROBOT_ID to the reviewed64-hex container ID, SUPERVISOR to the delivered unchanged m02a_owned_client.py, REQUEST to the re-prepared request.json and EVIDENCE to a fresh executor-local output directory outside the affected workflow if possible. These are script variables, not system options. Verify hashes and approved identity before starting. Exact one-shot command:

```bash
timeout --signal=TERM --kill-after=1s 16s \
  docker exec -i -e ROS_DOMAIN_ID=1 -e ROBOT_NAME=robot_1 "$ROBOT_ID" \
  /bin/bash --noprofile --norc \
  -c 'set -e; source /opt/ros/jazzy/setup.bash; exec python3 -B -c "$1"' \
  rrm-f00-sil-observer "$(cat "$SUPERVISOR")" \
  < "$REQUEST" > "$EVIDENCE/supervisor.json" 2> "$EVIDENCE/transport.stderr.txt"
```

Record command/UTC and monotonic times/exit without automatic retry. Source validation requires approved released/simulation flags, nonempty run/operator/stop/container binding and environment domain/name before ROS imports. Those declarations are not authentication: metadata entry checks remain mandatory. Unique child output is created exclusively; recorder never writes SUT config. Source sets no control authority and uses no control/lifecycle/parameter clients. Its normal8s snapshot preserves raw full state/odom/guard/task messages, sensor headers and bounded TF. It stops on unsafe/disconnected/unknown-landed/motion/task/fault/typed-graph contradiction or evidence failure; client exits10 for observed stop condition.

Read supervisor cleanup_status, child_returncode, source SHA, reaping/proc/group-absence fields and output_overflow, not transport status alone. Missing cleanup proof, outer timeout or interrupted transport stops the session; no second client/retry, remote process kill-by-name or SUT stop by Codex. Preserve stderr/partial evidence and notify PD for the approved intervention decision. Never use ARM/DISARM/SET_MODE/TAKEOFF/LAND or action cancellation as cleanup.

Only if transport and cleanup are healthy, use separately authorized bounded harvest of the exact diagnostic file (<=4MiB) into EVIDENCE/telemetry.jsonl. Example future transport: `timeout --signal=TERM --kill-after=1s 8s docker cp "$ROBOT_ID:$APPROVED_OUTPUT/telemetry.jsonl" "$EVIDENCE/telemetry.jsonl"`. Copy only the designated file; no logs/containers/workspaces recursively. Retain the original prepared manifest as EVIDENCE/manifest.json. A failed harvest stops without retry. No deletion/cleanup of container files is authorized. If useful, PD may supply an already-exported <=1MiB startup.log with source/epoch/window attribution; this release does not fetch container logs. Store command/exits/timestamps, hashes and actual identity alongside raw outputs.

## Offline analysis and review

```bash
python3 -B RRM/scripts/f00_sil_session.py evaluate --input "$EVIDENCE" \
  > "$EVIDENCE/results.json"
```

Evaluate only after all live activity ends. Inspect evidence_errors, missing_critical_topics, test_evidence_entry, current_state, selected_checks, timestamp_characterization, tf_edges and per-topic/service observations. Capture completion is distinct from requirement acceptance. Missing/stale or unregistered source timestamps, absent frames/truth, false guard, task authority, or unsafe motion never become PASS by parser success. No numerical acceptance tolerance is invented. Source freshness/clock associations and TF calibration need engineering review; current sample receipts do not supply that proof. Full startup is NOT TESTED by this8s existing-SUT snapshot; guarded rejection is retained as an open F00 finding, not a new native-guard failure verdict.

Archive hashes of all original artifacts and results; independent V&V roles/REC-01/zero-loss/original criteria remain open. Recommend the smallest next actual-F00 correction/runtime decision based on observed evidence. Do not apply the isolated startup gate, clear guard state, redeploy or repeat automatically. Retain SIL-05 AUT17 and SIL-06 trajectory procedures unchanged; M01-SF01 stays open. Stop for PD review.
