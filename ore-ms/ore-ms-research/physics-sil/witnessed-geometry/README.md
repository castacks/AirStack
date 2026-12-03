# M11-SIL-T23 independent native geometry acquisition

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `65c0e5d97`.

**BLOCKED before native warm-up.** The scene witness assumed every path returned by `Sdf.Layer.Traverse()` had an object exposed through `GetObjectAtPath()`. The runtime root included render-product relationship-target paths whose lookup returned `None`. The witness stopped on `ListInfoKeys()` before the first render step. No native frames were acquired, so neither frozen M04 criterion was scored. [Scene witness used in the run](scene_witness.py) · [T22 provenance qualification](../dual-product/README.md)

## Single authorized attempt

| Gate | Result |
| --- | --- |
| Preflight | The T22 Box receipt, archive and all 143 members verified. The pinned Isaac Sim 5.1 worker passed as UID/GID `1234:1234`. All 17 original pins checked before applying the observer overlay, and all 22 staged files checked in the worker. The current Box preflight passed write/readback. The 53 offline tests passed. |
| Runtime setup | Kit, OpenUSD 24.05 and authored-stage checks passed. The frozen camera setup verified `/World/ReceiptCamera` and the 33 × 25 `T13Geometry` render product. The worker applied the prescribed first 5 m session-layer translation and saved the runtime root and session before the scene check. |
| Scene witness | Root enumeration raised `AttributeError: 'NoneType' object has no attribute 'ListInfoKeys'`. The frozen capture stopped before its first warm-up step. The worker committed the error report before shutdown and the launcher rejected the attempt with exit 2. |
| Isolation and restoration | Docker recorded one create/start/die/destroy lifecycle. The worker and attach process exited with code 0. Both sampled worker PIDs were gone and operational container and process snapshots matched. |

## Archived layer diagnosis

Standalone OpenUSD 26.11 reproduced the same exception from the archived runtime root. Six render-product relationship-target paths had no Python spec object. Their owning `camera`, `orderedVars` and `products` relationship specs exposed `targetPaths`. The preflight tests used simpler render-product definitions and did not exercise this traversal case. [OpenUSD layer API](https://openusd.org/24.05/api/class_sdf_layer.html)

The independently composed pre-warm-up layers matched the frozen 5 m `/World` geometry and camera properties. The T23 root snapshot also recorded `timeCodesPerSecond=10`, `startTimeCode=-1`, `endTimeCode=0`, transient render setup and a physics-scene definition. The pinned Isaac source explicitly writes `timeCodesPerSecond` during `World` initialization. This describes the T23 setup snapshot. T22's root-layer text discrepancy remains a separate finding because T22 did not retain the changed fields. No before/after measurement bracket exists for T23.

The overlay applied T21's product-specific provenance checks and added the scene witness to the frozen acquisition. It retained the stage, camera, render steps, 5 m → 15 m → 5 m sequence and M04 scoring definitions. No second runtime was launched. [Launcher overlay](launch.patch) · [Scene-recording patch](scene.patch) · [Staged observer pins](OVERLAY_SHA256SUMS.txt)

## Verified archive

The Box archive is `ore_ms:ore-ms/ore-ms-research/m11-sil-t13/failed/m11-sil-t23-pdXANF5X.zip` with SHA-256 `18747321d54d5acec5de753531e5680eb4dc623357b863b1d535ffa16f864f92`. The independent download verified the receipt, ZIP and all 116 manifested files. The host audit, scientific disposition and standalone layer diagnosis all replayed byte for byte. Local evidence is under `/root/ore-ms-artifacts/m11-sil-t23.pdXANF5X`.

## Traceability

**M11 WP03 · V02/V05.** The register lists M04-R01 through M04-R05 and M06-R01 for WP03. This static geometry task maps M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The M06-R01 / INT-11 contribution follows `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. The scientific criteria remain exact support across all 825 pixels and maximum slant-range error ≤1 mm across the 25 target pixels. [T13 protocol](../fresh-geometry/README.md) · [T22 traceability](../dual-product/README.md#traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [M04 register](../../m04/REQUIREMENTS_TRACEABILITY.csv) · [M06 register](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

R4 cadence remains **FAIL**, INT-17 **OPEN/HOLD**, V09/V11 **INCONCLUSIVE**, and M11-R1 conditionally accepted.
