# M11-SIL-T56 SmokeRoom episode recovery

9 December 2026 UTC · ORE-MS-EXP-PER-001 · baseline `e555f72cc` ·
[T55 cohort qualification](T55_COHORT_QUALIFICATION.md).

**PARTIAL EVIDENCE.** The original SmokeRoom RGB and LWIR samples and
timestamp lists passed member-level integrity checks. The published
calibration files were recovered and hashed. No qualified target-positive or target-absent opportunity was
established. A01 and T54 were not run on this episode.

## Source selection and recovered evidence

Selected the **SubT-MRS SmokeRoom RC7** extracted recording. The earlier
audit uniquely mapped all 22,800 raw image-header timestamps to the
export and documented the two camera-to-IMU transforms. The project also
has a fixed paired sampling window. The ViViD++ alternative has released
rig transforms, native sensor headers and mocap pose. Its prior audit
leaves physical timing/binding uncertain, and its mocap concerns sensor
motion rather than task targets. Neither historical intake documents
independent positive and absent target annotations. SmokeRoom had the
stronger documented raw-to-export identity and the more direct bounded
recovery route. No ViViD++ files or other dataset were sought.
[SmokeRoom raw binding](../../../docs/research/smoke-reference-pose-findings-2026-11-16.md) ·
[ViViD++ intake](../../../docs/research/vivid-handheld-payload-intake-2026-11-17.md) ·
[Publisher release](https://superodometry.com/datasets)

Used the first two anchors of the existing 245 s clear window, 100 ms
apart, relative to the first RGB export stamp. Selected the nearest
native timestamp from each full camera timestamp list, without rounding,
offset fitting or interpolation. These are two unlabeled opportunities
within one recording. Selection was independent of image content and
does not assert a target or a negative. [Existing window protocol](../../../docs/research/smokeroom-track-persistence-2026-11-20.md)

| Offset from first RGB stamp | Original RGB file and timestamp (ns) | Original LWIR file and timestamp (ns) | LWIR − RGB |
| --- | --- | --- | ---: |
| 245.0 s | `cam_0/6013.png` · 1676768019055762539 | `thermal/7313.png` · 1676768019066666668 | +10.904129 ms |
| 245.1 s | `cam_0/6015.png` · 1676768019137238539 | `thermal/7316.png` · 1676768019166666670 | +29.428131 ms |

Twenty exact HTTP 206 ranges transferred **4,319,086 bytes** of the
9,248,440,073-byte extracted [publisher ZIP](https://drive.google.com/file/d/140UJgOCa-2itHUZQfwOK1zISD8XRGw51/view).
The directory lists 22,807 entries. Recovered members were the four
PNG payloads and the two complete timestamp lists. The two official
RC7 calibration YAMLs and the separate small reference ZIP were
also preserved. The full image ZIP and the raw ROSbag export were
omitted from the bounded recovery. The historical full-archive
SHA-256 is recorded in the manifest and cannot be compared with a
partial transfer. Member CRCs matched the original ZIP directory.
New SHA-256 values pin the exact recovered bytes. The committed
prior reports do not supply separate SHA-256 pins for these selected
members or standalone calibration and reference downloads.
[Episode manifest](T56_EPISODE_MANIFEST.json) · [Input and audit hashes](T56_INPUT_SHA256SUMS.txt)

## Qualification gates

| Gate | Result |
| --- | --- |
| Sensor payload | Four original images passed independent ZIP and PNG checks. RGB is 640×480, 8-bit and three-channel. LWIR is 640×512, 16-bit and single-channel. Each native PNG ordinal maps to one original increasing timestamp. |
| Registration and geometry | Official RC7 intrinsics describe separate RGB MEI and thermal pinhole projections. Published camera-to-IMU extrinsics are retained exactly, including the thermal source matrix's zero last row. Extrinsics relate rays but do not certify pixel registration for unknown scene depth. No published target point, per-target depth or common registered grid was recovered for these observations. No transform repair or registration was performed. |
| Exposure relationship | The nominal offsets above are exact in the recovered export. Historical raw headers support the origin of the values and the publisher describes hardware synchronization. Per-pair exposure intervals, start/end semantics and synchronization uncertainty were not independently established in this recovery. The nominal offset is neither observed exposure overlap nor a verified delivery receipt. |
| Independent target-positive and target-absent labels | **0 qualified positives, 0 qualified negatives.** The export contains camera/timestamp and IMU members. The checked reference ZIP contains only IMU and integrated odometry CSV payloads. These fields establish neither target presence nor pixel localization, and an unannotated image does not identify an absent target. |
| Candidate binding and frozen M10 input | The original image-to-export-stamp identity passes. The candidate-to-observation/target binding is absent. The raw images cannot directly supply the frozen 33×25 common grid, registered RGB/LWIR detector masks, candidate geometry and decision-time input metadata. No resizing, timing claims, candidate records or labels were manufactured to satisfy that contract. [M10 task corpus contract](../../m10/preflight/TASK_CORPUS_CONTRACT.md) |
| A01/T54 parity | **Not executed.** No opportunities passed integration qualification. No scene label store, decision output or forecast treatment was created. |

## Independent audit and disposition

The original-member recovery used Python `zipfile` on verified HTTP
byte ranges. The separate offline audit parsed the original ZIP64
central directory and local member headers directly, decompressed the
six selected members from retained ranges, compared exact member bytes,
checked ZIP CRCs and SHA-256, parsed PNG chunks and checked decompressed
scanline integrity. It independently enumerated the timestamp lists,
reselected nearest indices by a full scan, and reproduced both
cross-camera offsets. The calibration bytes were retained as published.
The reference ZIP CRC check and CSV header audit confirmed the pose and
IMU-only scope. Both scripts, raw ranges, receipts, member files, the
local acquisition manifest and audit output are retained under
`/root/ore-ms-artifacts/t56.7aA2Ke/`.

```sh
research="$PWD/ore-ms/ore-ms-research"
raw=/root/ore-ms-artifacts/t56.7aA2Ke
(cd "$raw" && sha256sum -c "$research/physics-sil/fusion-propagation/T56_INPUT_SHA256SUMS.txt")
python3 -B "$raw/audit.py" | cmp - "$raw/audit.json"
```

The minimum additional evidence for this episode is an original or
independently established task reference with a named target, its
registered pixel point/geometry and an explicit target-absent observation,
all bound to the native exposures. A qualified registration and exposure
mapping into the frozen M10 input contract is also needed. Recovery
stopped at those prerequisites after one pass.

This is WP05/V02/V07 sensor/provenance evidence and a WP07/V05/V09/V10
INT-16 data-readiness check, with no WP06 forecasting result. T54 retains
**CONTRACT PASS**. T55 retains its cohort data gap. INT-17 stays OPEN/HOLD,
V09/V11 stay INCONCLUSIVE, T47/T34 stay HOLD, T35 remains closed,
T50 remains INCONCLUSIVE and T51/T52 retain the PLIF qualification limits.
[Scientific status](../../M11_SCIENTIFIC_STATUS.md) ·
[Traceability register](../../m11/REQUIREMENTS_TRACEABILITY.csv)
