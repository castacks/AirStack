# M11-SIL-T24 USD scene-witness correction and acquisition readiness

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `6b247d9a3`.

**NOT READY.** The corrected witness reads all six relationship-target paths from the actual T23 root layer. Offline composition of its retained root and session layers still triggers the unchanged scene gate on the `/WriterOrchestrator` subtree and the authored playback bounds. T24 ran no Isaac instance and acquired no native frames. [T23 failure record](../witnessed-geometry/README.md) · [Traversal correction](traversal.patch)

## Traversal and scene findings

The archived T23 exception reproduced byte for byte in standalone OpenUSD 26.11. The replacement reads wrapped prim and property specs directly. For an unwrapped target path it resolves the owning relationship or attribute and records the target and corresponding list-op field. The owning spec retains the full list-op metadata. Other unwrapped paths and inconsistent target ownership raise explicit errors. Sorted traversal makes the report deterministic. The patch changes only `layer_fields` and retains T23's capture, scene admission, provenance and scoring code. [OpenUSD layer lookup](https://openusd.org/24.05/api/class_sdf_layer.html) · [Relationship target API](https://openusd.org/24.05/api/class_sdf_relationship_spec.html) · [Corrected overlay pins](OVERLAY_SHA256SUMS.txt)

The corrected witness enumerated 87 paths in the retained T23 runtime root, including the six camera, `orderedVars` and global `products` targets. The composed `/World` properties matched the frozen 5 m setup with the prescribed session translation. The unchanged gate reported two additional findings.

- `/WriterOrchestrator` and six child nodes are outside the scene gate's recognized namespaces. The pinned Replicator writer source identifies this graph as capture scheduling infrastructure and the retained session layer records its connections. The qualification does not reclassify it or bypass the current guard.
- The runtime root authored `startTimeCode=-1`, `endTimeCode=0` and `timeCodesPerSecond=10`. The pinned `World` source explains the rate. The archived setup has no render-step bracket with which to exclude an effect from the playback bounds on frame delivery. OpenUSD treats the bounds as playback metadata, and Kit Timeline can use them when playing the stage. The current metadata guard still rejects this combination. [OpenUSD time ranges](https://openusd.org/release/user_guides/time_and_animated_values.html#specifying-layer-start-and-end-times) · [Pinned Kit Timeline API](https://docs.omniverse.nvidia.com/kit/docs/omni.timeline/1.0.14/api/classomni_1_1timeline_1_1Timeline.html)

## T22 discrepancy

The verified T22 ZIP and all 143 files contain a false root-text equality flag and matching recorded camera pose, target pose and vertices. There are no runtime root exports or field-level differences, so the changed fields remain **UNRESOLVED**. The T23 authored-versus-runtime setup differences describe a different run and comparison. T22's product and frame provenance replay remains **PASS** for its static qualification. Its root evidence cannot qualify the effective scientific scene or frame delivery for the 5 m → 15 m → 5 m sequence. [T22 qualification record](../dual-product/README.md)

## Offline preflight replay

| Gate | Result |
| --- | --- |
| Source, filesystem and launcher | **PASS.** The pinned Isaac image identity matched. The T23 launcher reconstructed byte for byte and passed shell syntax. The host UID/GID `1234:1234` verified all 22 corrected staged inputs and passed output write/readback through the offline worker entry point. The T13, M04 and M11 package hashes verified. |
| Runtime layer traversal | **PASS offline.** The restored T23 setup reproduced the original exception and the corrected witness retained all six traversed targets and their owning properties. Camera pose, target pose, mesh vertices, relationship changes, and unsupported paths were exercised by focused controls. |
| Scene admission | **FAIL on the actual archived setup.** The two existing gate rejections above remain. Synthetic controls verified the 5 m → 15 m → 5 m scene transitions and rejection of measurement-relevant edits. |
| Provenance and scorer | **PASS offline.** The T22 native provenance audit reproduced its two independent associations and all six rejection controls. Frozen fixtures rejected stale geometry, missing completion and corrupt buffers. The unchanged scorer retains 825-pixel exact support and the 1 mm maximum for all 25 target pixels. T23's archived scientific disposition replayed as **BLOCKED**. |
| Archive integrity | **PASS.** The retained Box downloads for T22 and T23 matched both receipts, ZIP hashes and all 259 member hashes. |

All 61 focused and frozen regression tests passed. The offline record is under `/root/ore-ms-artifacts/m11-sil-t24.0pZtDzKP`. Its verified `SHA256SUMS.txt` digest is `f54b8891ef2b04a2c67d86c71c4ca4a677681b24db3a7066795329619aa4eb05`. [Focused regressions](test_traversal.py)

To replay the correction, use `native/input` from the verified T23 archive as `t23_input` and a standalone OpenUSD installation as `usd_python_path`.

```bash
physics_sil="$PWD/ore-ms/ore-ms-research/physics-sil"
test_dir=$(mktemp -d)
cp -a "$t23_input" "$test_dir/research"
geometry="$test_dir/research/physics-sil/fresh-geometry"
git -C "$geometry" apply --no-index --unidiff-zero -p1 "$physics_sil/witness-readiness/traversal.patch"
(cd "$test_dir/research" && sha256sum --strict -c "$physics_sil/witness-readiness/OVERLAY_SHA256SUMS.txt")
PYTHONPATH="$geometry:$usd_python_path" PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s "$physics_sil/witness-readiness" -v
```

A final acquisition needs a supported scene-equivalence disposition for the writer graph and playback bounds before spending another authorized launch. No scientific thresholds or T23 admission rules were changed.

## Traceability

**M11 WP03 · V02/V05.** The M11 register maps WP03 to M04-R01 through M04-R05 and M06-R01. The static scope preserves M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The M06-R01 / INT-11 contribution follows `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. [T23 and preceding traceability](../witnessed-geometry/README.md#traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [M04 register](../../m04/REQUIREMENTS_TRACEABILITY.csv) · [M06 register](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

R4 cadence remains **FAIL**, INT-17 **OPEN/HOLD**, V09/V11 **INCONCLUSIVE**, and M11-R1 conditionally accepted.
