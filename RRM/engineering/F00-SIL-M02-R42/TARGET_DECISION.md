# R42 target selection — BLOCKED — TARGET OR LIFECYCLE

2026-11-30 UTC · ore_proj · starting baseline 987d90078976dd5955d2195b3ad7cf91f40729ff.

No admissible isolated execution target was identified. No target was launched, changed, signaled or terminated. This is an evidence-backed target/lifecycle stop, not a failed matched capture or another instrumentation design cycle. No per-request timing result exists for R42.

## Actual discovery

Authenticated OSMO 6.2.10.fa46f7f09 queries, recorded with command arguments and UTC bounds in the R42 evidence directory, establish:

- All users, all names in pool `airstack`, RUNNING/PENDING/WAITING: one instance, `airstack-live-replan-ore-proj-one-gpu-5/workspace`, owner `oabolade`.
- All visible pools, active names containing `airstack`: the same one instance. Active names containing `rrm`: none. All active workflows owned by `oabolade`: the same one. Each focused result contains fewer than the 100 requested entries; no pagination truncation there.
- The broader unfiltered all-pools inventory is bounded to 100 entries and saturated. It includes unrelated users/jobs and is not evidence of global absence. No claim is made about inaccessible workflows or differently named targets with unprovided ownership/approval.
- The running instance is protected: workflow UUID `731047909eaa4a4c97f9d98b432c4248`, task UUID `9518aac32121470fafc278f26b5ac1fa`, pod `731047909eaa4a4c-9518aac32121470f`. Its existing nested Docker daemon is identified only after authenticated workspace association. It is not a spare target.

The actual server-submitted one-GPU specification was retrieved through `osmo workflow spec`. Its real definition name is **`airstack-live-replan-ore-proj-one-gpu`**, task **`workspace`**. This is the preferred *base definition for a future separate target release*, not an allocated new instance or an invented next workflow suffix.

Authoritative source: `https://airlab-share-01.andrew.cmu.edu/api/workflow/airstack-live-replan-ore-proj-one-gpu-5/spec`. Local capture: `RRM/evidence/F00-SIL-M02-R42/actual-submitted-spec.yaml`; public evidence projection: `actual-spec-public-projection.yaml`. These are evidence snapshots, **not submission files**: the CLI masks an operator SSH key and the public projection removes that binding. Credential names are references, not secret values. No available pool capacity or launch privilege is established by a successful read.

## Candidate assessment

| Real definition/mechanism | Evidence and configuration | Disposition |
|---|---|---|
| Actual submitted `airstack-live-replan-ore-proj-one-gpu` | Owner oabolade; workspace image pinned to a301f275…; ore_proj; 10 CPU / 1 GPU / 48Gi / 500Gi, rtxpro5000; one workspace | Preferred concrete base. Only allocated instance is protected -5. No separately approved held target or verified end-to-end lifecycle. Reject as a current execution target. |
| `osmo/workflows/airstack-live-replan-ore-proj.yaml` | Checked-in ore_proj template, workspace plus Cosmos, two GPU requests; normal autolaunch | Real template, not the actual one-GPU submitted configuration or an available held instance. No separate F00 release. |
| `osmo/workflows/airstack-dev.yaml` | Main/latest development configuration | Different source/image selection; no F00 target release or demonstrated lifecycle. |
| `osmo/workflows/airstack-live-replan-dev.yaml` | Development image digest placeholder and development settings | Unresolved image input; not a concrete deployable F00 target. |
| `.github/orchestrator/runner-workflow.yaml.j2` | Real ephemeral OSMO GitHub runner mechanism; JIT job/image inputs | No named approved F00 job/configuration. Do not enqueue unrelated CI or treat the template as target authority. |
| Sibling Compose stack in current workspace | Existing daemon, fixed Isaac names/IP, shared writable source/install, same domain 1 | Reject: not isolated from recovered R40 and no pre-start spare container. |

Source hashes are in `reviewed-sources.json`. Original guard/MAVROS/PX4/Isaac identities and unchanged original file/config hashes are in `preserved-current-identities.json`. Current health/readiness was not resampled; R40 READY is bounded historical evidence, not a present or continuous-state claim.

## Exact unresolved release

The missing capability is a separately owned/approved **held startup instance of the real one-GPU definition**, together with supported target-specific termination, absence verification, evidence export and original-selection restoration. R42 does not authorize its creation. No already approved alternative with these properties was found.

Request one PD/deployment-owner decision to release that isolated lifecycle, using the exact base and pinned outer image in `target-selection.json`, while excluding the protected R40 UUID. The release must supply the resulting real workflow/task identity (assigned by OSMO), resolved robot image/artifacts, private daemon/network/source storage, selected simulation-only FCU route, and an explicit supported teardown/restoration contract. Verify those scoped live facts before activation. Do not create a guessed instance identifier or restart R40 to obtain an opportunity.

This package is **not execution-authorized or deployment-ready**. See LIFECYCLE_REVIEW.md for the supported steps and missing technical guarantees. No F00 requirement verdict changes: 0 PASS / 0 FAIL / 28 INCOMPLETE-BLOCKED / 1 preserved exclusion.
