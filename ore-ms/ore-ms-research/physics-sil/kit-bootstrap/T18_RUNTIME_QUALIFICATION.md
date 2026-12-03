# M11-SIL-T18 Isaac Kit bootstrap runtime qualification

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `e91bb7e52`.

**FAIL at the launcher’s required runtime evidence check.** The single authorized `--smoke` run initialized Kit and exited cleanly at the container level. The launcher returned 2 because the worker never emitted `bootstrap.json`. The post-start `pxr` imports and authored-stage checks remain unqualified. No native acquisition or geometry scoring ran. [T17 launcher and acceptance criteria](README.md#separately-authorized-runtime-gate)

| Gate | Observed result |
| --- | --- |
| Preflight and isolation | The launcher matched the T17 reconstruction byte for byte. Offline preflight passed in the pinned Isaac Sim 5.1 image as UID/GID `1234:1234`. The smoke worker verified all 17 historical input hashes and the new bootstrap hash. Host inspection recorded an unprivileged, read-only container with network disabled, private IPC, exact scratch binds and one designated GPU. |
| Kit initialization | The log records `app ready` and `Simulation App Startup Complete` at 14.877 s and 18.656 s on the Kit startup clock. |
| USD and authored stage | **UNQUALIFIED.** The required gate record and USD version were absent. The shutdown marker is reachable even if a post-start check raises. |
| Shutdown and restoration | Kit logged `Simulation App Shutting Down` at 18.780 s. Docker recorded one `create → start → die → destroy` lifecycle, with exit code 0 and no OOM. Both sampled worker PIDs were absent afterward, and the container and operational process snapshots matched. The attached process returned 0 and the launcher returned 2 with `worker_gates_match=false`. |
| Native acquisition | `--smoke` skipped the capture branch. No capture directory or native buffers were produced. |

The pinned `SimulationApp` source was copied from a never-started container of the same image. Its default `fast_shutdown=True` is passed to Kit as `/app/fastShutdown`, and `close()` calls `shutdown_and_release_framework()`. The T17 bootstrap writes its report only after `app.close()`. Immediate process termination explains why the required record was lost despite a zero exit. The smoke was executed once on the pinned image. [T17 worker](bootstrap.py) · [T17 launcher patch](launch.patch)

The bounded next gate is to write and flush explicit USD, stage and error results before calling `app.close()`, then verify shutdown from the host lifecycle. Any further Kit run requires separate authorization.

## Verified evidence

The Box archive is `ore_ms:ore-ms/ore-ms-research/m11-sil-t13/smoke/m11-sil-t18-0hEURkzC.zip` with SHA-256 `455ce2ef40fd505dab46bf2d3e0cbc556a5b8cd80cde0c97b8e8546a70b6dd7f`. A second download independently verified the receipt, ZIP, and all 88 manifested files. The audit replay reproduced the same result byte for byte. The bundle contains the staged files and hashes, preflight and smoke logs, Docker lifecycle events, process and operational snapshots, and the installed-source shutdown diagnosis. Local evidence and the independent download are under `/root/ore-ms-artifacts/m11-sil-t18.0hEURkzC`. All eight T17 regressions and eight frozen T13 tests passed.

## Traceability

**M11 WP03 · V02/V05.** T17 maps M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The M06-R01 / INT-11 contribution follows `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. [T17 traceability](README.md#traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

R4 cadence remains **FAIL**, INT-17 **OPEN/HOLD**, V09/V11 **INCONCLUSIVE**, and M11-R1 conditionally accepted.
