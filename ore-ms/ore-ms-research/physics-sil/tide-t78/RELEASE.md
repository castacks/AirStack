# T78 independent DNS release receipt

**B. BLOCKED BY A SPECIFIC RELEASE PREREQUISITE**

The selected allocation needs scheduler-side evidence that the physical GPU UUID is assigned to the workflow exclusively for the execution window. The available Kubernetes record is HTTP 403. Local OSMO pod matching and the observed idle GPU demonstrate current assignment and occupancy. The T76 exception was specific to T76. The scheduler operator can supply the binding and exclusivity evidence for the PD’s separate T78 release. [Allocation observation](allocation-review.json) · [Historical HTTP 403](../tide-t75c/README.md)

| Entry check | Observation |
| --- | --- |
| Workflow | `airstack-dev-372` · `cceca84f4f1b49468db9916bef230210` · RUNNING, workspace pod matched |
| Lifetime | 17 h 21 min remaining at 23:09:21 UTC on December 14, 2026. The lease ends at 16:30:42 UTC on December 15. The latest possible entry under the 15-hour rule is 01:30:42 UTC on December 15, subject to a live check. |
| Observed GPU | `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`. The NVIDIA driver listed zero compute or graphics clients during the release preparation check. |
| Box | 660,963,795,953 bytes free. The dedicated `T78-IndependentA1` destination was absent from the live project listing and is pinned in the preparation manifest. |
| Seeds | Velocity 686010335, OU forcing 712262196, scalar 474896743. No match across the available execution and archive ledgers. The T76 launch index was independently read from Box and matched its recorded SHA-256. |

A fresh PD-submitted workflow is needed if the selected allocation has fewer than 15 hours remaining when the release is ready. [Seed nonuse receipt](seed-nonuse.json) · [Preparation manifest](release-preparation.json)

## Implementation and validation

- At the first native crossing of 60, the wrapper checks the state, seals the native checkpoint with RNG state, witness and provenance, and independently reads it back from Box before writing the equilibration assessment. A numerically valid terminal state with an invalid reference or first opportunity is preserved with a pre-sampling cursor. Archive failure stops execution. Valid Layer A admission uses the fixed sampling origin and inherited 1,201-opportunity and seven-checkpoint cadence. [Execution wrapper](execution.py)
- The adapter verifies numerical eligibility, native cadence, roster completeness, archive hashes and witness association before decoding scalar tensors. It seals Tier 2 development calibration before opening holdout scalars. Inconclusive equilibrium and material drift produce descriptive scores with `qualified_replication=false`. Both tiers use the original scoring functions from `c611e13a85a0f4ab7615891e438196d3965c5a3e`. The scorer freeze manifest retains SHA-256 `c008d74c3916045cbdd3efce28c940b97b56a2835a6d4bffcf599cabacf5b91d`. [Eligibility adapter](eligibility.py) · [Scorer freeze](../tide-t76/scoring-freeze.json)
- Seventeen bounded checks cover native crossing and seal order, preservation failure, rejected reference and opportunity, stationary and descriptive eligibility, numerical and roster rejection, payload integrity, scorer call parity, development/holdout isolation and release refusals. Fixtures exercise the frozen writer with small synthetic states and compare the adapter with the original scorer at the scoring interface. The manifest reuses the recorded CUDA, memory, D1–D4 and Box transport qualifications. [Execution tests](test_execution.py) · [Eligibility tests](test_eligibility.py) · [Release tests](test_release.py) · [Equilibrium tests](test_screen.py)

## Release binding

Running `python3 physics-sil/tide-t78/launch_t78.py` from the research directory verifies the preparation manifest. A later execution release needs a separate `T78-PD-release-v1` record binding its SHA-256, the workflow and device UUIDs, the live workflow deadline, and the scheduler evidence digest. The guarded entrypoint verifies that binding, source pins, the live allocation and archive, and physically reserves private scratch before solver initialization. No DNS history was run and no Box destination was created during preparation. [Guarded entrypoint](launch_t78.py) · [Release verification](release_gate.py)
