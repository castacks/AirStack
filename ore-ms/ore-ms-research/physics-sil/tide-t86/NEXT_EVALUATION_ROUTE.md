# Route selection for Program Director review

| Route | Existing starting point | Minimum outstanding requirement | Decision |
| --- | --- | --- | --- |
| Calibrated simulation | T58 independently verifies RGB/depth/instance geometry for two authored scenes | Qualified LWIR forward and detector transfer, RGB renderer-to-code calibration, paired registration/exposure, independently referenced attenuation and path/source discrepancy | Valuable geometry control. The missing calibrated physical sensor relation prevents this from closing the first blocker. |
| Existing independent observations | T56 original image and nominal timestamp identities with published rig metadata | Independent target/foreground support and depth, calibrated optical reference and radiometric modes, exposure and arrival measurements, qualified code mapping and task reference from the actual exposure | The necessary physical fields are absent in the reviewed evidence. A repeat search or relabeling of the existing pair would leave the path and metrology unqualified. |
| Minimal controlled physical bench | T57 timing and geometry design and M12 metrology requirements | Named owner, allocated rig, same-configuration traceable references, qualified clock/DAQ and approval, then one small operator qualification | **Primary route.** Independent path, detector mode and timing references can be measured under controlled geometry. No asset access or calibration is currently established. |

## One proposed task

Authorize a qualification-only RGB/LWIR observation-operator check on
one named, surveyed stationary bench path, contingent on a Director-accepted
rig dossier and facility approval. Its outputs are detector/reference mode
calibration, geometry and timing receipts, uncertainty and repeatability
results, and clear/degraded/obstruction control evidence within the
approved qualification scope. Retain a named failed criterion if any
critical transfer cannot be qualified. If there is no eligible rig dossier,
the task stops at intake. An already-qualified reference or calibration
record for the exact rig may satisfy the corresponding prerequisite.

The check supports a bounded observation-operator decision. It supplies
no forecast skill result, task reliability fit, broader path model or
physical sensor generalization by itself. No acquisition, bench
qualification, procurement, implementation or simulation was initiated.
[Procedure and gates](PHYSICAL_CALIBRATION_REQUIREMENTS.md) · [M12 intake disposition](../../M12_BENCH_READINESS_R1.md#phy-28-qualification-decision)
