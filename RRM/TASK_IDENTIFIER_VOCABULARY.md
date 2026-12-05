# RRM task identifier vocabulary

## Established terminology

| Term | Meaning and scope | Project record |
|---|---|---|
| `RRM` | Project namespace used for the program and its engineering workspace. | [Repository control directive](governance/ENGINEERING_DIRECTIVE.md) |
| `C001` | Campaign identifier under `RRM`. Campaign-level governance can apply to more than one authorized baseline. | [Campaign governance mandate](evidence/M00-C/GOVERNANCE_MANDATE.md) |
| `F00` | Baseline identifier in `RRM-C001-F00`. The original F00 remains frozen and qualification-blocked. Successor engineering evidence is scoped to its own campaign and configuration. | [Roadmap mandate](ROADMAP_MANDATE.md#project-objective-and-controlled-baseline) |
| `M02` | Active roadmap milestone for controlled SIL execution. A milestone groups work toward defined entry and exit evidence. | [Active milestone allocation](ROADMAP_MANDATE.md#active-milestone-allocation) |
| `SIL` | Software-in-the-loop, a verification phase spanning the roadmap's SIL preparation, execution, and performance and regression milestones. | [Active milestone allocation](ROADMAP_MANDATE.md#active-milestone-allocation) |
| `HIL` | Hardware-in-the-loop, the verification phase assigned to active M04. | [Active milestone allocation](ROADMAP_MANDATE.md#active-milestone-allocation) |
| `PD` | Program Director, the engineering-program decision authority named in the project governance records. | [PD disposition record](governance/GOV-001A/GOV001A_PD_DISPOSITION_RECORD.md) |
| `V&V` | Verification and validation. The roadmap assigns independent V&V qualification to M06 and also calls for independent review throughout M01–M05. | [Active milestone allocation](ROADMAP_MANDATE.md#active-milestone-allocation) |
| `G0` | The historical M00 readiness gate. Its recorded recommendation was to hold WP01 pending M00 technical review. | [G0 readiness recommendation](verification/reports/M00_G0_READINESS.md) |
| `G1`–`G8` | Historical planning gate identifiers from the superseded RA01 work-package proposal. `SAFE-03/TRR G5` identifies a distinct stage gate in the physical progression context. Resolve a gate against its governing record and applicable test or claim. | [Historical label and gate crosswalk](ROADMAP_MANDATE.md#historical-label-and-gate-crosswalk) |

## Proposed canonical display format

`RRM-C001-F00 — M02-SIL-R56`

Read left to right as **project → campaign → baseline → milestone → verification phase → engineering task**. For this campaign, retain the exact namespace, campaign and baseline tokens. Use uppercase milestone and phase tokens from the governing task and roadmap, with the milestone written as `M` followed by two digits. Use `R` followed by a positive decimal sequence number without leading zeroes. Join components within each group with hyphens and separate the two groups with a spaced em dash.

`R56` is the sequential engineering task identifier assigned by the R56 directive within the F00 M02 SIL series. The sequence identifies work independently of the outcome and carries no implication that earlier tasks executed. The literal `R` is retained without assigning it a spelled-out meaning. Keep established tokens and unresolved historical suffixes verbatim where the governing records supply only an identifier.

## Proposed naming and usage rules

1. **Uniqueness.** Use the full canonical identifier as the task key. A short label such as `R56` is suitable when the project, campaign, baseline, milestone and phase are already clear. Multiple evidence files or commits may belong to one task.
2. **Sequence.** Allocate task numbers in increasing order within the named baseline, milestone and phase series. Keep assigned numbers and gaps intact. Allocation records and predecessor references determine lineage when sequence numbers are skipped.
3. **Milestone and phase.** Take both from the authorized task and active roadmap. A phase may span multiple milestones. Resolve historical workstream labels using the roadmap crosswalk before using them to describe active milestone progress.
4. **Predecessors.** Record the predecessor's canonical identifier or its exact historical label, and link its authoritative handoff or evidence and commit SHA when available. If the designated predecessor has no confirmed record, state that explicitly and identify the last verified commit separately.
5. **New tasks and terminal dispositions.** Allocate a new identifier for a separately assigned scope or successor attempt. Continue under the same identifier for work within an open task's authorized scope, including evidence review and documentation corrections. Blocked, cancelled and unexecuted tasks retain their assigned identifiers and recorded dispositions. A separately authorized follow-up cites the prior task and receives its own identifier.
6. **Historical records.** Preserve existing titles, aliases, filenames, paths, evidence IDs and commit subjects. Link the original record when using a legacy label. Where a label is ambiguous, include the commit or evidence path.
7. **Evidence and handoffs.** Put the canonical identifier in new task handoff headings and in evidence report or manifest metadata. Record the evidence source, applicable configuration, outcome and commit reference where available. Preserve existing artifact paths and hashes when cross-referencing historical evidence. The identifier records scope; authority and qualification come from their respective decisions and evidence.

## Examples

| Identifier | Convention | Meaning |
|---|---|---|
| `RRM-C001-F00 — M02-SIL-R56` | Proposed canonical display | F00 task R56 in the M02 controlled SIL series. |
| `RRM-C001-F00 — M02-SIL-R54` | Proposed display of an existing task | F00 task R54 in the same series. Its recorded handoff uses the historical label below. |
| `M02-R54` and `F00-SIL-M02-R54` | Historical labels | R54 handoff heading and engineering directory, respectively. See the [R54 handoff](handoffs/F00_SIL_M02_R54_HANDOFF.md). |
| `F00-STARTUP-M04A` | Historical workstream label | Startup dependency-gate work that supports active M02. See the [roadmap crosswalk](ROADMAP_MANDATE.md#historical-label-and-gate-crosswalk). |
