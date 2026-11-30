# R43 — BLOCKED — EXTERNAL ACTION REQUIRED

2026-11-30 UTC · ore_proj · baseline cdb2591cc836d9b6599ab5ea96b388c191a0fc9e.

**The exact SDK image is verified locally and the frozen workspace is prepared, but remote immutable-input publication/access is not established. No target was created and no startup hold was released.** A separately allocated execution identity and live isolation/termination/restoration evidence do not exist yet. Do not label this deployment-ready or runtime-qualified.

## Proposed target, without an invented allocation

Definition identifier: **`airstack-live-replan-ore-proj-one-gpu`**, task **`workspace`**, pool **`airstack`**, existing owner of the source instance **`oabolade`**. Proposed configuration: `held-workflow.proposed.yaml`, derived directly from the R42 server-submitted one-GPU definition; the only functional changes are **OSMO_AIRSTACK_UP=false** and **AUTOLAUNCH=false**. Image/resources remain pinned outer a301f275… / 10 CPU / 1 GPU / 48Gi / 500Gi / rtxpro5000. The SSH binding remains null, so this review file is deliberately incomplete for submission. The existing entrypoint requires a real operator public key.

New allocated workflow/task/container/daemon identifiers: **UNASSIGNED**, not guessed suffixes. `target-release.UNRELEASED.json` defaults to false/null and the initial-prefix adapter refuses it. A release record is an operator gate, not proof of authority, simulation isolation or runtime safety. No currently running target is repurposed. Authenticated owner inventory still contains only protected -5/workspace; current task/pod association is reverified.

## Concrete progress since R42

- Read-only registry queries succeeded for exact outer, Isaac and published robot-cache digests. The required local robot image still has no published versioned tag or RepoDigest; the cache has different filesystem layers (only five leading diff-IDs match). No ABI incompatibility is inferred.
- A bounded read-only `docker image save` client reached120s and was stopped, with zero F00 process signals/retries. Its retained atomic temporary output subsequently proved complete offline:6,064,195,584bytes, SHA256 `51ec72d14a3af6326ca42edd71ac7cd0bcd22ab0a383c1f43fdc772a6eacb0f1`. All54blob digests,26ordered layers/config and11pinned SDK files match. Correct layered whiteout reconstruction was also verified. The payload is preserved locally outside Git; no upload or future target access is claimed. Original timeout evidence is retained alongside recovery/verification records.
- Original native/MAVROS executables, known mapped workspace libraries and scoped configuration were copied read-only into a **22-file checksummed restoration archive**. This is actual baseline-byte evidence, not a full image/workspace or a restored process.
- The installed Jazzy launcher supports executable-name prefix filtering. The small `initial_prefix.py` adapter reuses exact R37 planner/package verification for first starts, avoiding a prior running-process snapshot/shutdown. It adds no ROS service, callback or deadline change. The R37 DSOs are unchanged. The adapter is prepared offline, not operationally executed.
- A target-container termination/restoration contract now specifies supported SIGKILL container termination rather than graceful MAVROS SIGINT. The same three-second absolute stop deadline applies. **Supported mechanism is not measured latency:** actual target process/cgroup absence and original-mode startup remain live-only gates.
- **33 offline tests PASS**, plus Compose parser acceptance. Tests include actual archive staging/rollback, real original-byte integrity/restoration in temporary files, installed Jazzy command-prefix preparation and synthetic lifecycle failures. No test launched ROS, created a container, called a control interface or exercised live target teardown. Prior R42 hold-branch qualification is retained and its source hash remains unchanged.

## External actions, ownership and exit evidence

| Responsible role | Exact required action | Evidence needed to clear dependency |
|---|---|---|
| AirStack image/build maintainer | Review and hand off the already prepared exact SDK image and committed-source/materialized-install workspace archives listed in DELIVERY_MANIFEST.json. No new build/export/R40 interruption is needed. The22-file archive remains the known original restoration subset. | Existing image/config/layer/SDK proof, frozen workspace manifest and hashes; approve their artifact distribution. Future target loader must reverify checksums and scoped original/ABI identity. No replacement image by floating tag. |
| OSMO artifact/deployment owner | Publish those payloads and exact R37/R43 package as one immutable input set using supported OSMO dataset/file delivery; return the actual URI/version and access binding. Current registry read success does not authorize an upload or prove future task access. | Real immutable input URI/version/checksums and credentials/access for the future workspace. No made-up dataset identifier. |
| Program Director and OSMO deployment owner | Approve one separate held instance of the exact proposal, bind operator key/owner/actual identity, and explicitly approve the scoped capture plus target-container termination and one original-mode restoration startup below. Reserve a GPU and private workspace/daemon/network/storage distinct from R40. | Concrete release and actual assigned identity; measured isolation and simulation-only FCU before hold release. Conditional authority must include the proposed container termination; R37's old stop procedure is not reused. |

The supported lifecycle is specific and offline-tested as a contract; it is **not live verified**. The deployment owner must accept the three-second absence gate and failure escalation path before release. Kernel/daemon stalls cannot be made to meet a deadline by declaring cancellation successful. No new general infrastructure milestone is proposed.

Next single action: the OSMO artifact/deployment owner publishes the two already prepared local payloads under an actual immutable input URI/version, binds target read access, and returns the input manifest for the PD release. After that, only the listed target-specific live prerequisites and the one scoped release remain. Do not rerun broad discovery or redesign R37.

R40 native/MAVROS/Isaac/PX4 identities and original binary/config hashes remain unchanged; no current READY/health/stationarity claim is added. All 29 mappings and historical fields remain: 0 PASS / 0 FAIL / 28 INCOMPLETE-BLOCKED / 1 exclusion. Roadmap edit is unchanged and unstaged. Local commit only, no push.
