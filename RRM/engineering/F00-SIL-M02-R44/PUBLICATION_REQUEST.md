# R44 exact artifact publication request — PREPARED, NOT SENT

Request **RRM-C001-F00-M02-R44-PUB-01**. Date2026-11-30 UTC. Addressed for **PD routing to the authorized OSMO/object-storage artifact custodian for `airstack.AirLab.Apps_group_project`**. Named person/team and delegated custody authority remain unverified. No email/chat/GitHub request, upload, notification or other external communication was sent. The existing workflow submitter `oabolade` is not proof of artifact-custodian authority.

**Requested action:** confirm the project publication destination and publish the four exact existing artifacts listed below as one immutable, version-pinned OSMO input set, bind the eventual target consumer's read access, and return the acknowledgment fields below. Do not launch a workflow or release either startup hold as part of publication. No rebuilding/re-exporting/repacking or floating robot-image substitution is requested.

## Real destination and remaining authority

Authenticated service `https://airlab-share-01.andrew.cmu.edu` reports bucket **`airstack_osmo_dataset`**, path **`s3://airstack_osmo_dataset`**, associated with OpenStack project **`airstack.AirLab.Apps_group_project` / `3c5288f26c3141f8ab00a577b0c8bbf9`**. This is the actual project storage configuration, not an invented destination. **The named custodian must confirm its use for this release and choose/return the actual dataset name/version.** No dataset identifier, raw object key, storage endpoint or current object credential is invented.

The configured default is `osmo_default_dataset`, so the publisher must explicitly qualify the project bucket; never rely on the default. `mode=read-write` and `default_cred=false` are configuration metadata, not this principal's granted CRUD rights. Catalog access does not prove target download permission. Existing generic registry/Nucleus credentials do not automatically establish dataset-bucket access.

The remaining missing authority is one named/delegated AirStack project storage/OSMO dataset custodian and an authorized routing channel, plus confirmation of project destination and consumer binding. PD can resolve this assignment directly; no further engineering discovery or broad owner-evidence campaign is requested. Historical governance owner records corroborate that these appointments were not established; they are not used to impose older broad certification requirements on this bounded task.

## Exact artifacts, unchanged from R43

- **robot-d3580be0.verified.docker.tar** — 6064195584 bytes; SHA256 `51ec72d14a3af6326ca42edd71ac7cd0bcd22ab0a383c1f43fdc772a6eacb0f1`; source `/tmp/rrm-r43-delivery/robot-d3580be0.verified.docker.tar`.
- **f00-workspace-cdb2591cc.tar.gz** — 718388501 bytes; SHA256 `61b69432debca28c732888daa37f9f9dbd74b68ceba241d725fcf69a3f8d4e05`; source `/tmp/rrm-r43-delivery/f00-workspace-cdb2591cc.tar.gz`.
- **rrm-matched-r37-linux-x86_64.tar.gz** — 1024611 bytes; SHA256 `151ca3e8665d7cba0597d95a6fe3dd698cafc45a9f1c269c6b1992cae599b0b5`; source `RRM/evidence/F00-SIL-M02-R37/rrm-matched-r37-linux-x86_64.tar.gz`.
- **rrm-r43-release-review.tar.gz** — 12673029 bytes; SHA256 `c8b87fcc072a46088aa6c40929bb3d7bfca199b40b265e6761dcb45a9c7b4113`; source `RRM/evidence/F00-SIL-M02-R43/rrm-r43-release-review.tar.gz`.

Exact SDK image **configuration ID**: `sha256:d3580be0c6e27fbf0933ed41ac6ccf079074de842c3b834fa881b7822c5b544f`. It is not a pullable registry distribution digest. The image is delivered as the verified Docker-save archive; there is no published registry-manifest reference to claim. R43 verified all54blob/26ordered-layer/11SDK hashes. Workspace baseline is cdb2591cc836d9b6599ab5ea96b388c191a0fc9e, pinned submodules and materialized install;8865file hashes verified. These large payloads remain outside Git; source and hashes were rechecked in R44. No untracked roadmap edit or private runtime environments are publication inputs.

Intended definition/task: **`airstack-live-replan-ore-proj-one-gpu/workspace`**, poolairstack, R43 `held-workflow.proposed.yaml`; new allocated identity **UNASSIGNED**. Outer image remains a301f275… /10CPU/1GPU/48Gi/500Gi/rtxpro5000; Isaac remains3e08f31c…. Bind the operator SSH key and new submitting principal only under later target authority. Keep **OSMO_AIRSTACK_UP=false** and **AUTOLAUNCH=false** from task entry. Do not target or modify protected R40 workflow731047909eaa4a4c97f9d98b432c4248.

## Publisher procedure and access binding

1. Verify the four local source sizes and SHA256 against PUBLICATION_REQUEST.json; use the existing R43 payloads exactly. Copy to the approved artifact staging host if necessary under custodian authority, then reverify; no new simulation/container launch is needed. Avoid exposing source credentials/private env.
2. Confirm custody/destination and create the immutable version using supported dataset publication. Installed CLI syntax is `osmo dataset upload --processes 1 --threads 2 <confirmed-project-bucket/dataset:publication-tag> <four-verified-local-files>`. This is **an unsent operator instruction only**; the name/tag must be chosen by the authorized custodian. Use project bucket explicitly. Concurrency1x2 is a bounded transfer setting, not a F00 acceptance threshold. Do not invoke upload during R44.
3. Return the actual immutable numeric/versioned dataset reference from completed publication and exact object manifest. Pin this reference for workflow inputs; a mutable `latest` or chosen upload tag alone is insufficient. Keep versions immutable/no overwrite and identify retention/custody owner.
4. Bind the named future workflow submission/input-download identity for read/download of this exact version. Run the supported read-only `osmo dataset info`, `inspect`, and `check --access-type READ` on the **returned real reference**, recording actual principal/UTC/result. Verify object bytes through an approved download; once the held target exists, verify its received artifacts too. Neither successful publisher access nor a self-declared manifest proves target access. Do not request or commit secret credentials.
5. Publication is not lifecycle authorization. Preserve R40, do not create targets, release holds, start F00 processes, stage active preload, or grant flight/control access. Send acknowledgment via the PD-authorized route only.

## Required acknowledgment

Return request ID; named owner/team and authority reference; confirmed bucket; actual completed immutable dataset/version/reference; completion UTC; all four filenames/bytes/SHA256; consumer principal, access-check and object-verification results/UTC; retention owner; actual held target identity only if separately allocated. If access remains pending or no target exists, say so explicitly. `PUBLICATION_ACK.UNRECEIVED.json` is a blank response template, **not an acknowledgment**.

R44 status is BLOCKED — ARTIFACT OWNER ACTION. Publication/catalog/access outcomes and precise limits are in PUBLICATION_ACCESS.md. This request is concrete and ready for authorized routing; its creation is not delivery.
