# Replay qualification

| Scope and criterion | Verification | Result |
| --- | --- | --- |
| V11 deterministic science replay, all 11 original SHA-256 values | CPython 3.12.3, pinned NumPy 2.2.6 / SciPy 1.15.3, one OpenBLAS thread, frozen input and original submission pins. Replay once into scratch. | **PASS** 11/11 files, including the previously omitted 5,184-opportunity fusion decision CSV. Five original verification tests passed with the reconstructed CSV. |
| Original V09 aggregate transfer | Review the now-replayable paired corpus and frozen comparison. | **INCONCLUSIVE** for pooled gain. A01 minus B03 −0.57 percentage points, 95% scene-cluster interval −3.08 to +1.62. |
| Native T105 geometry and observation association | Regenerate 121 frames with the frozen recorder, input stage and pinned image. Compare recorded transforms, queried kinematic times and data bytes, and apply the T105 verifier. | **PASS** at T105 geometry scope. 121/121 depth files exact, all queried times and camera poses equal, calibration bytes equal, no missing/duplicated native references, and 840/860 cross-view depth agreements. |
| Exact native render replay | Compare original and fresh native output digests and writer identities. | **FAIL** for byte identity: 0/121 RGB files exact, 7/121 native writer references equal and stage exports differed in Replicator render-graph metadata. No new numerical RGB acceptance tolerance was declared. |
| IS05 full independent pinned stage/renderer replay | Check the requested end-to-end replay evidence and provenance. | **INCONCLUSIVE**. Exact CPU replay and T105 geometric replay close their stated scopes. Full native replay with exact observation pairing and a separate pinned reference remains unqualified. |

The original subject sources and inputs are immutable. The M11-R1
traceability file's later append-only extension is preserved; its
original hash was checked from the frozen submission. Wall telemetry
is outside the original 11 science-table hashes.
