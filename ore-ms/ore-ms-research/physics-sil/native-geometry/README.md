# M11-SIL-T20 native Isaac geometry verification

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `13ee10141`.

**BLOCKED at native render-product provenance.** The T19 Kit bootstrap, OpenUSD 24.05 imports and authored geometry checks passed. The frozen acquisition stopped before the first measured 5 m frame because the composed stage did not satisfy the singleton render-product check. There is no admissible 15 m frame and no full-frame support or slant-range score. [T19 runtime qualification](../kit-evidence/README.md) · [Frozen provenance check](../fresh-geometry/capture.py)

## Observed result

| Gate | Result |
| --- | --- |
| Preflight | The isolated worker passed as UID/GID `1234:1234` on the pinned Isaac Sim 5.1 image. All 17 historical pins and all 20 staged files verified. The predecessors' qualified bootstrap and all 96 T19 archive members verified independently. The current Box preflight archive and receipt passed write/readback. |
| Effective camera | `/World/ReceiptCamera` was verified at 33 × 25 with the frozen intrinsics and pose. The setup record identifies `/Render/OmniverseKit/HydraTextures/T13Geometry` as the requested product. |
| Native startup | The first warm-up produced a completion event without writer references. The second returned the same depth and instance reference `[7448, 30]` inside the step bracket and a matching completion event on product handle `195841`. The frozen worker saved the warm-up references and event witnesses. |
| First measured slot | The USD survey checked `products == [product]` and raised `ValueError: completion event cannot be bound to one render product` before the measured Replicator step. No measured native buffer pairs or complete geometry surveys were saved. The failed assertion did not record the enumerated product paths, so the evidence cannot distinguish an extra product from an absent or mismatched expected product. |
| Isolation and restoration | The single isolated container exited and was removed. Docker and attach returned 0. The pre-shutdown worker report preserved the provenance failure and the launcher rejected it with exit 2. Both sampled PIDs were gone and operational container and process snapshots matched. |

The adapter adds the frozen `on_native_capture` call to the qualified bootstrap and preserves T19's pre-shutdown reporting. It reuses the pinned image, Kit configuration, UID, mounts and launch bound. The stage, camera, target, timing, 5 m → 15 m → 5 m sequence and scorer retain their T13 definitions. All 24 frozen offline regressions passed. An additional offline control proved single dispatch and rejection of an injected provenance failure even when Kit exits with code 0. The live acquisition ran once. [Acquisition adapter](acquire.py) · [Launcher patch applied after T19](launch.patch) · [Frozen T13 protocol and scorer](../fresh-geometry/README.md)

## Verified archive

The Box archive is `ore_ms:ore-ms/ore-ms-research/m11-sil-t13/failed/m11-sil-t20-LblV6I3Z.zip` with SHA-256 `7d477ee175d6f51f7831d276978fd687922a6f0728f1c9741f939fc9b4e264a9`. An independent download verified the receipt, ZIP and all 103 manifested files. Both the independent audit and the host rejection replayed byte for byte. Local artifacts are under `/root/ore-ms-artifacts/m11-sil-t20.LblV6I3Z`.

## Traceability

**M11 WP03 · V02/V05.** T13–T19 map M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The M06-R01 / INT-11 contribution follows `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. The frozen scientific criteria remain exact agreement across all 825 support pixels and maximum slant-range error ≤1 mm across the 25 target pixels. [T13 traceability](../fresh-geometry/README.md#traceability) · [T19 traceability](../kit-evidence/README.md#traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

R4 cadence remains **FAIL**, INT-17 **OPEN/HOLD**, V09/V11 **INCONCLUSIVE**, and M11-R1 conditionally accepted.
