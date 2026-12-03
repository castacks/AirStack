# M11-SIL-T21 render-product provenance resolution

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `6853300af`.

**RUNTIME VALIDATION REQUIRED.** The pinned Isaac Sim implementation provides a concrete way to resolve a native completion event to a render-product path. The offline candidate joins that path to both writers and the dispatcher while retaining the frozen frame, scene-state and geometry checks. T20's retained evidence cannot be admitted retrospectively. T21 launched no Kit instance and acquired no frames. [Candidate patch](candidate.patch) · [Product witnesses](product_witness.py)

## What the T20 evidence establishes

The sealed T20 archive passed SHA-256 verification for the ZIP and all 103 manifested files. The second warm-up recorded matching depth and instance references `[7448, 30]` and an in-bracket `NEW_FRAME` with numerator `7448`, render status `0`, progression `1` and opaque product handle `195841`. The camera setup separately reported `/Render/OmniverseKit/HydraTextures/T13Geometry`. The warm-up record omitted the raw `results` field and a decoded product path. The numeric handle cannot be joined to the configured path after the process exited. [T20 evidence and archive](../native-geometry/README.md#verified-archive)

The first measured slot stopped in the survey before its render step. The singleton condition `products == [product]` failed. The rejected product list was never saved, so the archive cannot distinguish a second product from the expected product being absent from that traversal or having a different path. The witnessed failure is missing product identity. The retained warm-up provides timing evidence for that one event and no measured evidence of event-ordering failure or a stale geometry transition. [Frozen capture code](../fresh-geometry/capture.py)

## Supported interfaces and correction

- The pinned `omni.usd` 1.13.10 documents `NEW_FRAME` as a completion event and includes a product-path handle, render results and a software frame number. The shipped Isaac Sim camera implementation subscribes to `NEW_FRAME` and resolves the product by calling `parse_rendered_simulation_event(product_path_handle, results)` inside the callback. The candidate uses that same call and retains the resolved path with the event receipt. [Kit rendering event documentation](https://docs.omniverse.nvidia.com/kit/docs/omni.usd/1.13.10/Events.html#rendering-events)
- The pinned Replicator 1.12.27 writer graph stores the full attachment path in `inputs:renderProducts`. Its legacy packet carries product metadata under `rp_<leaf>` and a rational `reference_time` header. The candidate checks the actual graph input and packet metadata for both writers and compares the header to each sensor's `ReferenceTime`. It permits other products with distinct names and rejects a duplicate leaf name because the packet metadata uses leaf names. [Versioned Replicator Writer API](https://docs.omniverse.nvidia.com/kit/docs/omni_replicator/1.12.27/source/extensions/omni.replicator.core/docs/API.html)
- The installed `PostProcessDispatcher` is `SdOnNewFrame` and exposes `outputs:renderProductPaths` alongside the reference-time outputs. The candidate checks that membership and independently requires exactly one decoded completion for the target product and frame. The frozen checks still require matching depth, instance and dispatcher references, monotonic brackets, stable product handle, successful completion, matching before/after survey, buffer integrity and the rendered scene-state guards. [Versioned SdOnNewFrame interface](https://docs.omniverse.nvidia.com/kit/docs/omni.syntheticdata/0.6.13/GeneratedNodeDocumentation/OgnSdOnNewFrame.html) · [Frozen admission and scorer](../fresh-geometry/verify.py)

The candidate is an overlay for a scratch copy of the pinned acquisition and admission files. It leaves the original paths and hashes available for replay of T13–T20. Source comparison confirmed the survey predicate, decode, score and full-run verification functions were retained, with the product-specific join added to frame admission. Nineteen offline tests passed, including a same-frame completion from another product, wrong or missing product evidence, duplicate target completions, stale completion time, inconsistent references, stale rendered geometry and the full-frame scoring controls. All 24 frozen regressions also passed. The pinned implementation was inspected by copying source from stopped containers that had never been started. The source hashes, archive audit and test logs are under `/root/ore-ms-artifacts/m11-sil-t21.51VQMtVo`. Its verified manifest SHA-256 is `ec5fd326f3062f5be85ce159839d42ddfaecb1928f89a6704022698749d908d3`. [Offline tests](test_product_witness.py)

To replay offline from the repository root, use the `native/input` directory extracted from the verified T20 archive as `t20_input`.

```bash
physics_sil="$PWD/ore-ms/ore-ms-research/physics-sil"
test_dir=$(mktemp -d)
cp -a "$t20_input" "$test_dir/research"
geometry="$test_dir/research/physics-sil/fresh-geometry"
cp "$physics_sil/fresh-geometry/test_t13.py" "$physics_sil/render-provenance/product_witness.py" "$geometry/"
git -C "$geometry" apply --no-index --unidiff-zero -p1 "$physics_sil/render-provenance/candidate.patch"
PYTHONPATH="$geometry" PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s "$physics_sil/render-provenance" -v
```

## Bounded runtime gate

One separately authorized, non-scientific qualification on the pinned image can use the two existing static warm-up steps with a distinctly named second product. Record the actual stage product inventory, both writer graph paths and packet receipts, dispatcher paths and reference, and the decoded product and native identity from each completion. Require one independently bound target frame and reject a distractor completion with the same frame number. Stop if the native decoder fails, the expected product is absent, or the writer and dispatcher product observations disagree. The candidate needs its own staged manifest for the changed observer and admission files. The frozen T20 launcher continues to enforce the original pins.

Successful runtime qualification would permit a separately authorized 5 m → 15 m → 5 m acquisition with the existing scene, camera, measurements, timing, admission guards and scientific scoring protocol.

## Traceability

**M11 WP03 · V02/V05.** T20 maps M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The M06-R01 / INT-11 contribution follows `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. Scientific acceptance remains exact support across 825 pixels and a maximum slant-range error ≤1 mm across all 25 target pixels. [T20 traceability](../native-geometry/README.md#traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

R4 cadence remains **FAIL**, INT-17 **OPEN/HOLD**, V09/V11 **INCONCLUSIVE**, and M11-R1 conditionally accepted.
