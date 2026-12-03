# M11-SIL-T13 fresh Isaac geometry verification

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `d336f34ac`.

**READY FOR LIVE AUTHORIZATION.** The stage, offline admission and science scoring checks, stopped-container isolation, and persistent Box readback passed preflight. The renderer and its native callbacks must pass the live state checks on the pinned image. Native geometry remains unmeasured for T13. [T11 comparison](../verification-recovery/README.md) · [T12 archive disposition](../archive-verification/README.md)

## Geometry and native state

The single-layer USDA keeps the original camera and quad paths, 33 × 25 resolution, `fx=fy=20`, `cx=16`, `cy=12` on integer pixel centers, 0.1–16 m clips, metre units and Z-up stage. The camera origin is `[0,0,1]` with optical right/down/forward along stage +X/−Z/+Y. The only renderable surface is the independently surveyed, single-sided quad facing the camera, centered at `[0,15,1]` with half-extents 2 m. T13 authors the 15 m position directly. The original 15 m control reached it by translating a 10 m quad. T13 freezes a 5 m → 15 m → 5 m sequence using session-layer translation only. Each measured position is static during its capture. [Fresh stage](stage.usda) · [Original stage](../../static-isaac-capture-r1/input/stage.usda) · [Historical 15 m control](../../STATIC_ISAAC_GEOMETRY_RETRY_R4.md)

Two fixed startup steps at 5 m establish the native reference watermark. Each measured slot takes one bounded Replicator step with render completion enabled. A USD observer independently records the composed quad vertices, camera transform, camera parameters, stage units and render product before and after the step. The separate depth and instance writers must deliver inside the step bracket, with the same fresh `ReferenceTime` as the dispatcher. The native `NEW_FRAME` event must independently match its numerator and show successful completion on the sole render product. The evidence retains host monotonic bracket and callback timestamps, the timeline readback, and the native rational frame reference. [Capture worker](capture.py) · [Existing native writer](../../static-isaac-annotator-r3/capture_one_r3.py)

The raw center pixel `(16,12)` must map to the target and follow the measured 5 m → 15 m → 5 m depth transitions within a deliberately coarse 1 m state margin. The guard pixel `(21,12)` must follow hit → miss → hit in both the instance and depth observations. Fresh identifiers paired with the earlier geometry fail this check. This directly addresses T04's reported stage edit with unchanged rendered buffers. Both guards are admission checks. The scientific score independently uses the entire 15 m frame and the 1 mm range criterion. [T04 stale-state result](../acquisition/provenance/README.md) · [Pinned Replicator annotator API](https://docs.omniverse.nvidia.com/kit/docs/omni_replicator/1.12.27/source/extensions/omni.replicator.core/docs/API.html)

## Scientific score and evidence

The scorer decodes the original little-endian native float32 depth and uint32 instance arrays. Per-frame SHA-256 values are recorded at acquisition and checked before decoding. Target support must agree exactly at all **825** pixel centers, with **25** target pixels and **800** background pixels and no unexplained instance labels. For each of the 25, convert camera-forward depth to slant range using the ray norm. Frozen M04 and the independent analytic reference must agree, and the maximum absolute native residual must be **≤1 mm**. The score retains disagreement coordinates and range residuals, with binary32 quantization reported separately. A provenance-valid frame can return a scientific **FAIL**. [Independent scorer](verify.py) · [Frozen M04](../../m04/geometry.py) · [T11 acceptance criteria](../verification-recovery/README.md#one-bounded-geometry-experiment-after-evidence-recovery)

The durable destination is the existing ORE-MS Box project, under `ore_ms:ore-ms/ore-ms-research/m11-sil-t13`. A capture bundle contains the raw native pairs, frame and survey records, the staged source and fixture bytes, host and image metadata, the score, and a per-file SHA-256 manifest. The exporter writes an immutable ZIP, downloads it and compares its SHA-256. It then publishes and reads back a separate verification receipt. Capture completion requires both readbacks. A separately labeled failed-capture bundle can preserve the evidence from a stopped acquisition. [Persistence code](persist.py)

## Preflight and live procedure

Eight offline tests passed, including fresh identifiers over stale geometry, incorrect surveys, missing completion provenance, corrupted buffers, valid provenance with a scientific discrepancy, and failed export or corrupted readback. OpenUSD 26.11 validated the real authored stage and the composed geometries at 5, 15 and 5 m. The pinned Linux/amd64 image was present, and stopped-container inspection verified the GPU-scoped, private, nonprivileged launch design and the exact mounts. Box returned the offline preflight bundle and its receipt with matching digests. The preflight evidence contains only offline metadata and checks. [Offline tests](test_t13.py) · [Stopped-container launcher](live.sh)

The Box preflight object is `m11-sil-t13/preflight/offline-preflight-52a6db30391d.zip` under the project research folder, with SHA-256 `ffafee548bc6e3fc442dcbc5c3e57dc9abdf2e32b7e532fbc1b0dbc595269d32`. Local preflight logs, source pins, and the Box receipt are sealed in `/root/ore-ms-artifacts/m11-sil-t13.FO9d2eMg` with manifest SHA-256 `35a6b8e9c17975b92103f315a2b434fd7b176474fbeae797045c925476c4a6a9`.

After separate written Director approval, choose a unique run ID, an approved GPU UUID, and a new scratch directory on the capture host. From this directory run the stopped-container check before the live command, using separate scratch paths.

```bash
bash live.sh --preflight "$approval" "$run_id-check" "$gpu_uuid" "$check_dir"
bash live.sh "$approval" "$run_id" "$gpu_uuid" "$scratch"
python3 persist.py "$scratch/run" "$run_id" "$scratch/box-verified.json"
```

The launcher stages read-only inputs in a private, networkless container with one GPU and no hardware device binds. It bounds host attach to 180 seconds. Stop on pin or isolation mismatch, a missing or stale pair, survey disagreement, a failed render-state guard, timeout, nonzero exit, or changed operational container state. Keep the raw logs. The launcher removes its isolated container, rechecks input hashes and compares operational container identity, image, start time and restart state. After stopped-run review, `python3 persist.py "$scratch/run" "$run_id" "$scratch/box-failed.json" --failed-capture` can retain incomplete evidence. If durable export fails, keep local scratch until Box readback succeeds. [Launch and restoration checks](live.sh)

For independent review, download the ZIP identified by the Box receipt, verify its SHA-256, extract into a new directory and run `sha256sum --strict -c SHA256SUMS.txt` there. Then run `python3 input/physics-sil/fresh-geometry/verify.py capture` and compare its output to `score.json`.

## Traceability

**M11 WP03 · V02/V05.** The scoped comparison exercises M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The geometry comparison contributes to M06-R01 / INT-11 in the chain `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. This is the static single-surface scope from T11–T12. [T12 traceability](../archive-verification/README.md#exact-t11-traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [M04 register](../../m04/REQUIREMENTS_TRACEABILITY.csv) · [M06 register](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

R4 exact cadence remains **FAIL**, INT-17 **OPEN/HOLD**, and M11-R1 conditionally accepted. The T13 decision governs the separately scoped static capture.
