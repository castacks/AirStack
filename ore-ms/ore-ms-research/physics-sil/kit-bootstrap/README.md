# M11-SIL-T17 Isaac Kit runtime bootstrap correction

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `b563c2587`.

**RUNTIME TEST REQUIRED.** The startup order is corrected and the isolated worker passed offline preflight. The corrected post-initialization checks still require one separately authorized Kit startup. T17 launched no Kit instance and acquired zero scientific frames.

## Diagnosis and correction

T16 started `/isaac-sim/python.sh` with its worker preflight script. After resolving the `SimulationApp` factory, the script tried `from pxr import Usd, UsdGeom` before constructing the app. The import failed and the Isaac bootstrap printed its initialization-order warning. Inspection of the stopped, pinned `linux/amd64` image confirmed Isaac Sim `5.1.0-rc.19+release.26219.9c81211b.gl` and the wrapper's use of Kit's packaged Python. The retained T04 run used the same image digest and successfully used `pxr` after constructing `SimulationApp`, with a different experience configuration. That history establishes that the image contains working USD bindings in an initialized Kit context. The corrected T13 configuration still needs its own runtime test. [T16 logs and launch record](../permission-corrected-geometry/README.md) · [T04 runtime record](../acquisition/provenance/README.md) · [NVIDIA Isaac Sim 5.1 standalone Python](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/python_scripting/manual_standalone_python.html) · [NVIDIA post-start USD import example](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/replicator_tutorials/tutorial_replicator_scene_based_sdg.html)

The launcher stages the same 17 T16 inputs and adds the new bootstrap as an eighteenth file. It checks the 17 historical pins on the host and verifies the full staged manifest in the worker. The worker verifies output write, fsync and readback before Kit. Live modes construct one `SimulationApp` with the frozen T13 settings, check that operational extensions are disabled, then import USD and run the existing authored-stage and runtime interface checks. Smoke mode closes the app there. The separately authorized acquisition mode would use the same app to call the frozen `on_native_capture` entry point. [T16 pins](T16_INPUT_SHA256SUMS.txt) · [Worker gate implementation](bootstrap.py) · [Launcher patch](launch.patch) · [Frozen capture](../fresh-geometry/capture.py)

| Readiness gate | T17 evidence |
| --- | --- |
| Worker filesystem | **PASS** in pinned image under UID/GID `1234:1234` using packaged Python 3.11.13. The host verified all 17 original hashes and the worker verified those plus the new bootstrap. Directory traversal, output write/readback, exact scratch mounts and isolation passed. Offline preflight requested zero GPU devices. Before/after operational container and process snapshots matched byte for byte. |
| Python/Kit initialization | **NOT RUN** in T17. Offline regressions cover constructor failure, post-start USD failure, cleanup, and successful smoke ordering using test doubles. |
| Native acquisition | **NOT RUN.** The smoke dispatch skips native capture. Offline tests verify distinct native failure reporting and one call to the frozen capture function on the same app in acquisition mode. |

All eight T17 regressions and all eight frozen T13 tests passed. The T13, M04 and M11 package hashes also verified. The local evidence tree `/root/ore-ms-artifacts/m11-sil-t17.55dleFVu` includes the stopped image inspection, worker logs and gate report, source manifest, operational snapshots and test results. `SHA256SUMS.txt` verified on readback with digest `ccc8031c2471c94af8149cf90aa29499d97a7faf487cf3141ac5ba01de1f251e`. [T17 regression tests](test_bootstrap.py)

## Separately authorized runtime gate

Assemble the launcher from this checkout. Use a new scratch path for each command and the GPU UUID designated for the later smoke. The offline mode accepts the GPU identifier for platform metadata and exposes no GPU to the worker.

```bash
export T17_RESEARCH_ROOT="$PWD/ore-ms/ore-ms-research"
physics_sil="$T17_RESEARCH_ROOT/physics-sil"
launcher_dir=$(mktemp -d)
cp "$physics_sil/fresh-geometry/live.sh" "$launcher_dir/live.sh"
git -C "$launcher_dir" apply --no-index --unidiff-zero -p1 \
  "$physics_sil/permission-corrected-geometry/launch.patch" \
  "$physics_sil/kit-bootstrap/launch.patch"
bash -n "$launcher_dir/live.sh"
bash "$launcher_dir/live.sh" --preflight T17-OFFLINE "$run_id-preflight" "$gpu_uuid" "$preflight_dir"
```

After separate written approval for a non-acquisition Kit startup, run this once on the pinned image in the same isolated environment with the designated GPU.

```bash
bash "$launcher_dir/live.sh" --smoke "$smoke_approval" "$run_id-smoke" "$gpu_uuid" "$smoke_dir"
```

Require `filesystem=PASS`, `python_kit=PASS` with the reported USD version, `native_acquisition=NOT_RUN`, `kit_closed=true`, clean host exit, matching operational snapshots and no `capture` directory. The smoke performs no explicit app update, frame step or acquisition. Stop and retain logs on any hash, isolation, startup, import, USD configuration, shutdown or restoration failure. A successful smoke clears only the bootstrap gate. Native readiness still requires separate acquisition authorization, current durable Box preflight, and the frozen T13 scene-state and frame checks. [T13 live gates, scoring and evidence procedure](../fresh-geometry/README.md)

## Traceability

**M11 WP03 · V02/V05.** T13–T16 map M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The M06-R01 / INT-11 contribution follows `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. The 5 m → 15 m → 5 m protocol retains exact support across all 825 pixels and a maximum slant-range error of ≤1 mm across all 25 expected target pixels. [T13 traceability](../fresh-geometry/README.md#traceability) · [T14 result](../live-geometry/README.md) · [T15 result](../corrected-geometry/README.md) · [T16 traceability](../permission-corrected-geometry/README.md) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

R4 cadence remains **FAIL**, INT-17 **OPEN/HOLD**, V09/V11 **INCONCLUSIVE**, and M11-R1 conditionally accepted.
