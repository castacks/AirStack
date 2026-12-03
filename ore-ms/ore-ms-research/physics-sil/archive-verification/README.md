# M11-SIL-T12 archived 15 m Isaac geometry verification

ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · WP03 · `ore-ms-orb-development` · T11 predecessor `4fa045bd1`.

**EXTERNAL EVIDENCE BLOCKED.** The original R4 retry archive was not recovered. A subsequent authenticated Box search also found no matching archive or control buffers in the project research and backup folders. Its depth and instance-ID arrays, survey, and frame records remain unavailable. The tracked manifest digest and member hashes match the historical record. Archive integrity could not be verified without the original archive, and no native pixels were scored. [T11 frozen protocol](../verification-recovery/README.md) · [Original retry record](../../static-isaac-geometry-r4/retry-verification.json)

## Discovery outcome

| Source | Result |
| --- | --- |
| Local project artifacts and candidate archive paths | The recorded directory `/root/ore-ms-artifacts/static-isaac-geometry-r4-retry.XUIjeQHu` is absent. Searches of the project tree, artifact and staging roots, mounted OSMO inputs/outputs and workspace, Docker volume directories, and scratch found no matching native buffer filename, archive basename, or project archive candidate. An exact-content scan of 3,300-byte files in those roots yielded no payload match. |
| Local Git object store | All three 3,300-byte blobs were compared to the two expected native SHA-256 digests. Neither matched. The repository retains the original report, pin list source, stage and fixture, including historical custody metadata for the two reviewed native rays. |
| Google Drive and GitHub Actions | Exact-name and broader project-archive Drive queries returned no results. The one push run returned for the original capture source commit was the documentation workflow. Its artifact list was empty. [Matching Actions run](https://github.com/castacks/AirStack/actions/runs/45950088178) |
| Documented Box project root `ore_ms:ore-ms` | After the user supplied refreshed authorization, read-only recursive listings examined 487 research files and 1,658 backup files. No archive basename, control-15 path, depth buffer, or instance buffer matched. The search covers the visible project research and backup folders. An archive stored elsewhere or under an unrelated name remains possible. [Project storage convention](../../../DATA_STAGING.md) |

The recovery contact is the AirLab custodian of the **27 November 2026 R4 retry execution workspace**, capture source commit `2f6e80f8a549d41df5fa36c3ff5b5a744b83383d`. The tracked records name the original local archive but provide no remote archive URL or individual custodian. Restore read access to that exact archive or the pinned subset through the original workspace, an authorized share link, or a working Box reader with access to the project archive. [Capture and isolation record](../../STATIC_ISAAC_GEOMETRY_RETRY_R4.md)

## Exact recovery pins and admission

The original `SHA256SUMS.txt` and required records below are relative to the original archive root. The machine-readable list includes **23 recovery pins**, covering the original manifest, six control files and the source, camera, image, survey-review and run provenance records. The T11 admission gate governs the required provenance. The checked-in stage and fixture independently match their original member digests. [Exact recovery checksums](RECOVERY_SHA256SUMS.txt)

| Required archive member | Expected SHA-256 |
| --- | --- |
| `SHA256SUMS.txt` | `463b63e32eef35d191f74e11ff1cebbde0057e0caee936ddde6c73fc42535f7e` |
| `run/capture/control-15/depth.f32le` | `9c8df310e109228484048fcec919f60e14b3e6ea93c163212cb3aa65fd388bda` |
| `run/capture/control-15/instances.u32le` | `ede0a6519f996875b3afb27444c6892c24bd95eff7dd24f171beaf42e5bde010` |
| `run/capture/control-15/survey.json` | `5c04d3bcf66b07fb8389fd3b6e65b391f5f6dba76037a5aef67790cfd5aae848` |
| `run/capture/control-15/frame.json` | `9ccd53a185e5e0ef4041b2c43ae5d1a30fc2c1ef41fee24fcc56d3fb05d88554` |
| `run/capture/control-15/readiness.jsonl` | `8c07a2b601a24c64da426d19d02ecd0a939287fdcb1b7dabaca021c9dfaab4d5` |
| `run/capture/control-15/phases.jsonl` | `e01c7f183b517db9a18e8181349314325b0d3855f352f5960661e86900bf0ae0` |

To check the full requested recovery set after local restoration, set `archive` to its root and `repo` to the AirStack checkout.

```sh
(cd "$archive" && sha256sum --strict -c \
  "$repo/ore-ms/ore-ms-research/physics-sil/archive-verification/RECOVERY_SHA256SUMS.txt")
```

The identity check must resolve the original native pair `[7704,30]` at native time `0.4000000059604645 s` to the captured render product, effective camera, and independently surveyed 15 m opaque quad using the same-frame journals and label metadata. Only then can the frozen T11 comparison score exact target support at all **825** pixel centers and the **25** target slant ranges with the **1 mm** maximum residual. The two rays in the historical summary retain their prior scope. This attempt stopped at archive admission before scoring.

The independent admission screen agreed with the original and T11 Git records and reproduced the missing-file disposition byte for byte on two runs. Frozen M04 and M11 manifests and the T11 evidence seal verified. Search and admission evidence is retained under `/root/ore-ms-artifacts/m11-sil-t12.od4ZNtS6`, with `SHA256SUMS.txt` digest `6c16bd330ed28fa8e3ba42298fa29e56eb96f286797552dfb64221668fd15d17`.

## Exact T11 traceability

**M11 WP03 · V02/V05.** The M11 register covers M04-R01–R05 and M06-R01. The scoped 15 m comparison exercises M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08. Direct dependencies are `MATH-07 ← MATH-03, INT-08`, `MATH-10 ← MATH-08` and `INT-08 ← INT-07`. The geometry comparison contributes to M06-R01 / INT-11 within the preserved chain `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. AC02 remains open for independent simulator agreement. [T11 traceability](../verification-recovery/README.md#evidence-and-requirements) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [M04 register](../../m04/REQUIREMENTS_TRACEABILITY.csv) · [M06 register](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

M11-R1 remains conditionally accepted. R4 cadence remains **FAIL**, INT-17 **OPEN/HOLD**, and V09/V11 **INCONCLUSIVE**.
