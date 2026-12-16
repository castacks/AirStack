# Single-path qualification

## Selected record and first blocking boundary

Inspect exactly one physical candidate record, the first pair from T56's
already fixed 245.0 s SmokeRoom RC7 anchor. The original left RGB member
is `cam_0/6013.png`, 640×480, RGB 8-bit. The LWIR member is
`thermal/7313.png`, 640×512, single channel 16-bit. The original export
stamps are 1676768019055762539 and 1676768019066666668 ns respectively.
The **+10.904129 ms** difference is an export-stamp subtraction. It
carries no measured exposure synchronization bound. The anchor was
selected before inspecting image content and the retained images are
unlabeled. The second pair in the receipt is outside T86 qualification.
[Manifest](../fusion-propagation/T56_EPISODE_MANIFEST.json)

Published RGB MEI and LWIR pinhole intrinsics and camera-to-IMU
transforms supply rig metadata. The thermal source transform's zero
last row was retained as published in T56. Integrated odometry and IMU
are rig references. The first missing boundary is **independent scene
target/foreground geometry and slant path bound to the native optical
exposures**. There is no named target and observed target state, scene
depth, first hit, surveyed endpoints, visible support, or qualified
common pixel mapping for this pair. Intrinsics, rig pose and image
ordinal cannot supply those fields. The pair is partial sensor evidence.
It is insufficient to establish a partially surveyed physical target
path. [T56 gates](../fusion-propagation/T56_SMOKEROOM_EPISODE_RECOVERY.md#qualification-gates)

The record also lacks synchronized path transmission/extinction and
reference uncertainty, serial/optics/mode-bound radiometry and noise,
physical exposure/arrival events, qualified issue/decision codes and
independent task labels. Bit depth identifies a storage format, with
radiance conversion, correction state and display processing
unestablished. No inference from nominal clear-window designation,
apparent heat or display values was used. [Field register](MEASUREMENT_FIELD_REGISTER.md)

## Existing evidence and changes since intake

| Record | What remains reusable | Relevance to the selected path |
| --- | --- | --- |
| [T49 acquisition](../public-data-qualification/T49_PUBLIC_DATA_QUALIFICATION.md), [T50 scalar result](../tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md), [T51 PLIF assessment](../plif-observation-qualification/T51_PLIF_OBSERVATION_QUALIFICATION.md), [T52 calibration check](../plif-observation-qualification/T52_EVIDENCE_AND_CALIBRATION.md) | DNS solver scalar, normalized acetone PLIF housing ROI estimates and PID voltage with their documented supports. T52 recovered and verified the two PLIF CSVs and dictionaries. | None measures co-timed physical optical depth on the SmokeRoom ray. The head-dependent PLIF response limitation stands. No measurement operator or prior rejection was reanalyzed. |
| [T53 readiness](../fusion-propagation/T53_INTEGRATION_READINESS.md), [T54 controls](../../m10/forecast-consumer/evidence/controls.json) | Traceability and optional synthetic veto, including a frozen M08 replay; both M08/M09 PF1 contexts had zero admissions. | No physical path or actual forecast receipt for the selected pair. |
| [T55 intake](../fusion-propagation/T55_COHORT_QUALIFICATION.md), [T56 recovery](../fusion-propagation/T56_SMOKEROOM_EPISODE_RECOVERY.md) | T56 added verified bytes, native stamp lists, published rig calibration and independently audited reference-member headers to T55's partial leads. | The reference headers cover IMU and integrated odometry. T56 recorded zero qualified integration opportunities and no perception/forecast execution. |
| [T57 design](../fusion-propagation/t57-design/README.md), [T58 scene verification](../target-scene-validation/README.md) | Prospective timing, survey and label custody criteria; T58 subsequently verifies native Isaac RGB/depth/instance geometry against independent USD truth. | Simulation evidence is separate. Native LWIR, registration and detector-domain transfer were refused in T58. |
| [T82 geometry](../tide-t82/OBSERVATION_REQUIREMENTS.md), [T84 independent evidence](../tide-t84/INDEPENDENT_EVIDENCE_REQUIREMENTS.md), [T85 design](../tide-t85/CALIBRATED_EVALUATION_DESIGN.md), [M12 readiness](../../M12_BENCH_READINESS_R1.md) | Prospective measurement and acceptance design, supported by the synthetic analyses. | No new path-specific physical measurements, allocation or independent timed reference is evidenced there. |

T86 checked the named records and targeted Git history through the
T85 baseline. The T56 packet and M12 readiness/protocol files had no
subsequent revisions in the checked lineage. T58 and T82–T85 add the
distinct simulation, mathematical and design evidence above. The
retained T56 packet directory was absent in this workspace. This
qualification relies on its committed manifest and prior audit, without
rereading or retrieving archived raw files. No general search was
reopened. The available records establish enough missing fields to close
this audit. The disposition concerns the audited records and does not
assert that physical equipment is unavailable.
