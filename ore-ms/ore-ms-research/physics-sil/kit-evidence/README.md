# M11-SIL-T19 Kit bootstrap evidence finalization

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `e5fe0595d`.

**PASS on independent offline replay of the single authorized smoke.** Kit initialized in the pinned Isaac Sim 5.1 image. Post-initialization USD imports and the frozen authored-stage checks passed with OpenUSD 24.05 (`Usd.GetVersion()` returned `[0, 24, 5]`). The worker committed and flushed `bootstrap.json` before calling `SimulationApp.close()`. Docker recorded a zero exit and complete cleanup. The initial launcher returned 2 because its host verifier assumed that Kit's startup-complete banner and Python's flushed report marker arrived in execution order. The corrected host verifier accepted the original evidence offline. Kit ran once. [T18 failure and shutdown diagnosis](../kit-bootstrap/T18_RUNTIME_QUALIFICATION.md) · [T19 worker and verifier](finalize.py)

## Qualification evidence

| Gate | Observed outcome |
| --- | --- |
| Preflight and frozen inputs | The isolated offline preflight passed as UID/GID `1234:1234`. The smoke worker checked the 17 historical pins and both bootstrap files. The T13, M04 and M11 package hashes also verified. The bounded launcher accepted only `--preflight` and `--smoke`. |
| Runtime and authored stage | Kit reported `app ready` and startup completion. The report records passing USD imports, runtime interfaces and the frozen authored checks for metre scale, Z-up, target vertices and topology, camera intrinsics and pose. Stage SHA-256 is `6d39e9e9ebe418d84c57ff1d5faa4b009e087362e491255de78da21d19bb4670`. |
| Report durability and order | The worker fsynced the report, atomically renamed it, fsynced the parent directory and flushed the report hash to the log before calling `close()`. Its SHA-256 is `4ca9cc2ffbc3c15b2fb9757949f20fe19b795af118bd19dbae3e267011d4cdab`. The log shows Kit ready, then the matching hash marker, then Kit shutdown. |
| Host termination and isolation | Docker recorded one create/start/die/destroy lifecycle. Docker and attach both returned 0, with no OOM. Both observed worker PIDs were absent afterward. The audit verified exact scratch mounts, private IPC, no network, no explicit device binds, one designated GPU request and matching operational snapshots. |
| Scope | The smoke did not enter the scientific acquisition path. No native buffers or geometry scores were produced. |

The raw log places the Python marker at line 494, the startup-complete banner at line 496 and the shutdown banner at line 498. The installed vendor source emits the startup-complete banner from inside `SimulationApp.__init__`, before the worker can record a passing check. The reviewed host verifier requires the earlier Kit-ready line, the startup-complete and shutdown banners, the exact report hash before the shutdown banner, and clean process exit. It accepts the demonstrated buffering order while still rejecting missing, partial or altered reports, premature shutdown, failing stage checks and disagreement with host exit. The raw launcher failure and both verifier results are retained. [Regression tests](test_finalize.py)

## Reproduction

Assemble the launcher in a scratch directory from the frozen T13 launcher and the three ordered patches. Run filesystem preflight in its own scratch directory. Any future Kit smoke requires separate authorization.

```bash
export T19_RESEARCH_ROOT="$PWD/ore-ms/ore-ms-research"
physics_sil="$T19_RESEARCH_ROOT/physics-sil"
launcher_dir=$(mktemp -d)
cp "$physics_sil/fresh-geometry/live.sh" "$launcher_dir/live.sh"
git -C "$launcher_dir" apply --no-index --unidiff-zero -p1 \
  "$physics_sil/permission-corrected-geometry/launch.patch" \
  "$physics_sil/kit-bootstrap/launch.patch"
git -C "$launcher_dir" apply --no-index --unidiff-zero -p1 "$physics_sil/kit-evidence/launch.patch"
bash -n "$launcher_dir/live.sh"
bash "$launcher_dir/live.sh" --preflight T19-OFFLINE "$run_id-preflight" "$gpu_uuid" "$preflight_dir"
```

The final offline suite passed eight T19 tests, eight T17 tests and eight frozen T13 tests. [T19 launcher patch](launch.patch)

## Verified archive

The Box archive is `ore_ms:ore-ms/ore-ms-research/m11-sil-t13/smoke/m11-sil-t19-KcrrQpwj.zip` with SHA-256 `b4e874aff3b6919c7ad49457f8e379d589e436b04266ccbaaa93517283a48ff0`. A second download verified the receipt, ZIP and all 96 manifested files. Both the independent audit and the reviewed host verifier reproduced their results byte for byte from the download. The local evidence and readback are under `/root/ore-ms-artifacts/m11-sil-t19.KcrrQpwj`.

## Traceability

**M11 WP03 · V02/V05.** T18 maps M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The M06-R01 / INT-11 contribution follows `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. A native geometry result still requires a separately authorized acquisition under the frozen 5 m → 15 m → 5 m protocol, with exact support across 825 pixels and maximum slant-range error ≤1 mm across the 25 expected target pixels. [T18 traceability](../kit-bootstrap/T18_RUNTIME_QUALIFICATION.md#traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

R4 cadence remains **FAIL**, INT-17 **OPEN/HOLD**, V09/V11 **INCONCLUSIVE**, and M11-R1 conditionally accepted.
