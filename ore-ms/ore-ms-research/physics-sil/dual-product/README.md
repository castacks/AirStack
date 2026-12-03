# M11-SIL-T22 dual-render-product provenance qualification

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · predecessor `caa2f3654`.

**PASS for render-product provenance after offline replay of the single authorized run.** The shipped Isaac decoder resolved both products at native reference `[11601, 30]`. Four distinct writer graphs, native packet metadata and dispatcher outputs independently agreed on the association. Six invalid associations were rejected. [Probe](probe.py) · [Independent audit](audit.py) · [T21 qualification gate](../render-provenance/README.md#bounded-runtime-gate)

## Observed runtime evidence

| Product created by the probe | Decoded completion handle | Depth and instance-ID reference | Earlier completion for the same product |
| --- | --- | --- | --- |
| `/Render/OmniverseKit/HydraTextures/T13Geometry` | `191489` | `[11601, 30]` | `11600` |
| `/Render/OmniverseKit/HydraTextures/T22Distractor` | `191745` | `[11601, 30]` | `11600` |

The composed inventory also contained Kit's default viewport render product. Both probe products used `/World/ReceiptCamera` at 33 × 25. During the second step each probe product had one successful completion for numerator `11601` and one depth and instance-ID packet pair. The packet metadata named the corresponding product, and five dispatcher reads at `[11601, 30]` listed both full paths. The earlier `11600` completions in the same bracket established a product-specific watermark before each accepted event. The first step recorded only the distractor's `11599` completion. [Native completion event contract](https://docs.omniverse.nvidia.com/kit/docs/omni.usd/1.13.10/Events.html#rendering-events) · [Dispatcher outputs](https://docs.omniverse.nvidia.com/kit/docs/omni.syntheticdata/0.6.13/GeneratedNodeDocumentation/OgnSdOnNewFrame.html)

The post-run audit replayed mismatched references, duplicate completions, stale completions, absent completions, cross-product completions and cross-product writer attachments against the recorded native evidence. All six controls were rejected. The original audit stopped on unequal in-memory root-layer serialization. Its source and rejection are retained. The reviewed audit checks the frozen stage file hash and the matching effective target vertices, target pose and camera pose. The differing root-layer fields were not captured. The reviewed audit also checks freshness against an earlier successful completion for the same path and handle within either of the two fixed startup steps. Both products satisfied that check with actual earlier completions. No simulator rerun was used. [Audit regression tests](test_audit.py)

## Isolation and scope

The pinned Isaac Sim 5.1 worker used UID/GID `1234:1234`. All 17 historical pins and 21 staged files verified. The Box preflight bundle passed write/readback. The host recorded one create/start/die/destroy lifecycle, zero attach and process exit codes, no remaining probe PIDs and matching operational snapshots. The run used private IPC, no network and the designated GPU. OpenUSD 24.05 and the T19 authored-stage checks passed. [Launcher overlay](launch.patch)

The recorded camera pose, target pose and vertices matched at the start and end of the two static steps. The probe retained metadata and native frame receipts. No scientific geometry buffers, 5 m → 15 m → 5 m sequence or M04 score were produced. The provenance result is scoped to the pinned runtime and this static qualification. The reviewed offline suites passed 48 tests.

## Verified archive

The Box archive is `ore_ms:ore-ms/ore-ms-research/m11-sil-t13/smoke/m11-sil-t22-UZVTVnc3.zip` with SHA-256 `51a0f1854a056aa3b950ad2ba9add147bde3deb64d22cd2fc56754f2b97469e1`. An independent download verified the receipt, ZIP and all 143 manifested files. The host audit and both versions of the provenance audit reproduced their recorded results byte for byte. Local evidence is under `/root/ore-ms-artifacts/m11-sil-t22.UZVTVnc3`.

## Traceability

**M11 WP03 · V02/V05.** T21 maps M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The M06-R01 / INT-11 contribution follows `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. The scientific criteria remain exact support across 825 pixels and maximum slant-range error ≤1 mm across all 25 target pixels. [T21 traceability](../render-provenance/README.md#traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

R4 cadence remains **FAIL**, INT-17 **OPEN/HOLD**, V09/V11 **INCONCLUSIVE**, and M11-R1 conditionally accepted.
