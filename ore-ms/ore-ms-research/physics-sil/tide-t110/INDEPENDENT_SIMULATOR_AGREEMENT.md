# Independent simulator agreement

| Criterion | Verification | Result and disposition |
| --- | --- | --- |
| Native WP03 non-boundary first hit | Render the frozen 33×25 camera and target/blocker placements at the three reference positions. Decode Replicator instance IDs against the independent frozen polygon reference. | **PASS**, 2,379/2,379 non-boundary IDs. Of 96 exact-edge pixels, 28 differed and are retained separately. |
| Native WP03 non-boundary ray range ≤1 mm | Convert native axial depth to ray range with the frozen intrinsics. Compare independently expected ray range at each non-boundary finite hit. | **PASS**, 273 comparisons, maximum error 1.92 μm. |
| Full IS07 fixture | The frozen plan also requires ≤0.1 px projected controls, pose controls, exact paired stamps and two independent pinned captures. | **INCONCLUSIVE** at full scope. The three native captures are positional cases in one Kit run, with native writer references. These are not physics-time/TF pairs or two independent fixture campaigns. |
| M11-R1 modeled geometry and coupled-path agreement | Replay the original independent WP03/WP05 CPU controls under the original scientific comparators. | Original matched numerical verdicts retained. All science files matched their frozen bytes. |
| AC02 and AC05 wider validation | Check reference provenance and capability coverage against T104/T109 boundaries. | **INCONCLUSIVE** for whole-simulator agreement. **BLOCKED BY EXTERNAL INPUT** for a qualified physical regime reference. WP03 compares clean opaque geometry to an independent analytical reference. |

Native Isaac supplied depth and first-hit segmentation. Externally
implemented T87 optical/radiometric and atmospheric operators remain
separate. Neither the native comparison nor the exact CPU replay
qualifies native LWIR or physical optical transfer.
[Fixture plan and reference](../../isaac-readiness/GEOMETRY_FIXTURE_PROTOCOL.md) · [Numerical evidence](results.json)
