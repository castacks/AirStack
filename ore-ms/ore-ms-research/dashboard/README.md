# ORE-MS Engineering Dashboard

Open [index.html](index.html) from this checkout in a browser. It works over
`file://` with embedded styles and JavaScript. Repository evidence links open GitHub files on the ore-ms-orb-development branch. GitHub, Box and OSMO links require connectivity and the usual permissions.

The sidebar opens a view and stays visible on desktop. The document catalog groups the indexed sources by research purpose. Search opens matching collapsed groups and restores their default state when cleared. The DNS and stochastic group is ordered by the latest Git change date at the source revision. Search, milestone and qualification filters combine
across views. Clear restores the selected view. The timeline shows selected
task dispositions followed by Git history up to the stated source revision.
The work breakdown preserves the dispositions from the WBS and shows direct
predecessors. A WBS disposition and a scoped qualification can describe
different evidence. See the [reconciliation](RECONCILIATION.md).

| Qualification | Meaning |
|---|---|
| PASS | The named check met its criteria within the stated scope. |
| FAIL | The named check missed a required criterion. |
| INCONCLUSIVE | Available evidence does not resolve the claim. |
| BLOCKED | A dependency or authorization is outstanding. |
| DEVELOPMENT ONLY | Exploratory or engineering evidence with a limited claim. |
| NOT EVALUATED | The named check has no result in this snapshot. |

## Regenerate and validate

Run from the Git repository root with Python 3.10 or newer and Git.

```bash
python3 ore-ms/ore-ms-research/dashboard/build.py
python3 ore-ms/ore-ms-research/dashboard/build.py --check
python3 ore-ms/maintenance/check_docs.py
```

Use `build.py --at YYYY-MM-DDTHH:MM:SSZ` with the displayed generation timestamp
to reproduce the exact HTML for the same inputs. The build imports canonical
milestone titles, WBS rows and direct dependencies, indexes tracked research
documents, and reads Git history at the source revision in `records.json`.
The source revision is the committed Git history cutoff. The HTML also
fingerprints the referenced local evidence, including same-commit updates.
The verification command checks that fingerprint, complete output,
milestone references, WBS IDs, curated Git references, archive digest pins and
GitHub source paths against the local checkout and local navigation targets. It also checks the retained T69–T73 dispositions, T71
stationarity values, T73 comparison data the T74 disposition and scores, the T75 scalar parity receipt, and the T75A release disposition and bounded CPU fixture against their evidence. Review scientific scope against the linked records and
use authorized CLI access to verify external evidence as needed.

For a browser check, open the local file with networking disabled. Visit each
sidebar view, search for `T71`, filter M11 by FAIL, clear the filters, inspect a
GitHub source link and repeat at a narrow viewport. Verify that the page
identifies observations as dated snapshots.

## Update after every completed task

1. Update `records.json` in the task's local commit. Record the scientific
   outcome, gates, dated infrastructure changes and evidence references as
   applicable. Retain prior failures and source verdicts. Stage new source
   files before building so the document inventory can see them.
2. Record the committed source revision available at generation time. Cite the
   current in-flight task's evidence files directly. Its own commit hash is
   available when generating the next snapshot.
3. Regenerate, validate links, milestone references, dispositions and evidence
   provenance, and include the records and generated HTML in that task commit.

## Before workflow expiration

Perform a separate check with enough time to preserve task evidence. Use the
actual OSMO query and specification to recheck identity, allocation and
deadline. Inventory durable evidence and any workflow-only outputs or active
recordings. Preserve eligible artifacts under the approved archive procedure,
verify read-back hashes, and record any provisional or unresolved items.
Confirm that the dashboard shows the latest task dispositions and correctly
dates infrastructure observations. See the
[initial preservation receipt](OBSERVATIONS.md) and the
[Isaac lifecycle procedure](../physics-sil/tide-gpu-qualification/T69_G5_LIFECYCLE.md).
Task completion drives the regular dashboard update schedule.
