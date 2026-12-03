# M11-SIL-T14 live Isaac geometry verification

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `3f1a32592`.

**BLOCKED at worker startup.** The single authorized isolated launch exited before the capture worker opened. The frozen 5 m → 15 m → 5 m sequence produced **zero native frames**. Full-frame scoring is unavailable across the 825-pixel field and its 25 expected target pixels. [T13 procedure and acceptance criteria](../fresh-geometry/README.md)

The frozen T13 stage and implementation hashes and the M04 and M11 manifests verified. Eight offline tests passed. The stopped container matched the pinned Isaac image and approved mount layout. The Box preflight transferred and read back a labeled metadata ZIP and receipt. Its SHA-256 is `c9174c51f2bdaab0aea2b3d4b8c781efe777c99b616fe207bafe26a2a0652646`.

The T13 launcher staged the input tree with `cp --parents`, retaining a root-owned `0700` directory at `input/physics-sil`. The image invoked Python as UID/GID `1234:1234` with capabilities dropped. Python reported `[Errno 13] Permission denied` opening `/capture-input/physics-sil/fresh-geometry/capture.py`. Docker records show one start and exit code 1. The log also contains an early GPU initialization diagnostic whose effect on a corrected run is unverified.

An offline scratch copy reproduced the error using UID/GID `1234:1234` with supplementary groups cleared. Granting read and traversal on staged directories allowed that UID to open the script, and all staged file hashes remained identical. The stopped-container preflight checked mount placement and isolation without testing whether the worker UID could traverse the staged paths. A future separately authorized attempt needs a readable staging tree and a UID-level access check before the start. The original failure record was preserved.

The container ran with no network, two scratch binds, a read-only root, private IPC, all capabilities dropped, and no explicit device binds. Its sole device request was the selected GPU. The mounts excluded the operational AirStack scene and its control interfaces. The launcher removed the diagnostic container, rechecked the inputs, and verified byte-identical operational container snapshots. [T13 isolation procedure](../fresh-geometry/live.sh)

The failed-run ZIP and receipt were written to Box under `ore_ms:ore-ms/ore-ms-research/m11-sil-t13/failed/m11-sil-t14-R888LnLo`. The ZIP SHA-256 is `3ab0a209eca99f5cb0c7f51de9463af9a9d2bf4318776b629ab2427f69281eb3`. The `.verified.json` receipt reports `failed_capture`. The evidence includes the staged inputs, startup log, container state, isolation and restoration records, and a per-file SHA-256 manifest.

An independent download matched the receipt and ZIP SHA-256 and verified all 27 manifested files. The local evidence tree is `/root/ore-ms-artifacts/m11-sil-t14.R888LnLo`. Its SHA-256 manifest digest is `770f1a34b4ecd730eb8ef115ed1bda20b526c681ed207f5657b1a6fbba4eb7cf`.

**M11 WP03 · V02/V05.** The scoped comparison retains M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. Its contribution to M06-R01 / INT-11 retains `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. The independent acceptance limits remain exact target support and a maximum 1 mm slant-range error. [T13 traceability](../fresh-geometry/README.md#traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependency register](../../17_TASK_DEPENDENCIES.csv)

R4 cadence remains **FAIL**, INT-17 remains **OPEN/HOLD**, V09/V11 remain **INCONCLUSIVE**, and M11-R1 remains conditionally accepted.
