# M11-SIL-T05 stochastic environmental dynamics verification

2 December 2026 UTC. The frozen M05–M06 stationary, advected Gaussian optical-burden field is **SUPPORTED** by mathematical checks and by an independently sampled offline stochastic implementation. **Actual Isaac Sim verification is NOT YET TESTABLE.** The available Isaac evidence contains no independently evolved scalar environmental-state series. [Prospective protocol](PROTOCOL.md) · [Frozen design and thresholds](plan.json)

## Exact traceability

Project ORE-MS-EXP-PER-001, Phase IV, M11 Independent Simulator Verification, branch `ore-ms-orb-development`, predecessor T04 `fb506dea0`. T05 was frozen in `95fc56040` before generating results. The authoritative primary assignment is **WP04, V02/V06**, covering M05-R01–R04 and M08-R01. The selected process is the dimensionless, zero-mean latent optical burden in the unchanged M06 `stochastic` profile. It has period 64 m, velocity 1 m/s, time constant 6 s, stationary SD 1, and spectral weights 0.2/0.5/0.3.

| Requirement | Official WBS and scope in T05 |
|---|---|
| M05-R01 | `MATH-11 ← MATH-09` and `MATH-13 ← MATH-11`. Stationary OU distribution and conditional transitions. Prescribed regime switches remain in the historical M11 suite. |
| M05-R02 | `MATH-12 ← MATH-06`. Periodic kernel, spatial sign change, and distinct co-moving and fixed-world time correlations. |
| M05-R03 | `MATH-14 ← MATH-13`. Exact transition and composition over split steps. Historical Euler and long-run checks remain in the original M11 evidence. |
| M05-R04/R05 and M06-R02 | M05-R04 links `MATH-09` and `MATH-13`, and M05-R05 links `MATH-09 ← MATH-06, PHY-13`. M06-R02 links `PHY-22 ← PHY-13, PHY-17` and `INT-09 ← INT-08, PHY-10`. T05 checks the bounded burden at path midpoints through the unchanged adapter. This is a limited interface check at the WP05/V02/V07 boundary. Spectral transfer and range/extinction identifiability retain their earlier dispositions. |
| M08-R01 | `MATH-21 ← MATH-18, MATH-20` and `ML-10 ← MATH-17, ML-09`. The 6 s known-state conditional check tests the shared transition law. The M08 forecaster was outside the subject. |
| M06-R01/R07 | M06-R01 links `INT-09 ← INT-08, PHY-10`, `INT-10 ← INT-09, PHY-18`, `INT-11 ← INT-10` and `INT-12 ← INT-11, PHY-19`. M06-R07 links PHY-24 and the physical aspects of INT-11/INT-12. Native geometry is supporting context and cross-simulator parity remains open. |

Latent-field agreement leaves M06-R04 paired detector ensemble verification to its existing evidence. [M05 traceability](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [M06 traceability](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [M08 traceability](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [M11 traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependency catalog](../../17_TASK_DEPENDENCIES.csv)

## Mathematical consistency

**SUPPORTED.** Over the four WP04 step lengths at SD 1 and 1.1, the matrix exponential and numerical diffusion integral matched the frozen transition. The largest observed discrepancy plus the reported quadrature error estimate was `1.34e-14` against `1e-12`. QUADPACK warned about roundoff at the tighter integration request. A separate 60-digit closed-form check put the maximum absolute error of the reported decay and variance terms at `1.71e-16`. The 2 + 4 s composition error was `3.33e-16`, the kernel error `4.44e-16`, and wrap error zero at the locked coordinates. The true M06 adapter agreed with the independent midpoint logistic calculation within `6.66e-16` over 4,096 samples. These are mathematical consistency checks for the prescribed model. [Independent covariance and quadrature](covariance.py) · [OU exact discretization and covariance](https://users.aalto.fi/~asolin/sde-book/sde-book.pdf#page=102)

## Independent stochastic agreement

**SUPPORTED.** Each principal arm sampled 65,536 independent realizations. The unchanged M06 trajectory driver used distinct Python Random seeds. The reference used separate PCG64DXSM draws from a Cholesky factor of the joint point/time covariance, with no call into the subject kernels. All 51 positive contrasts met the frozen interval-equivalence gates over 17 endpoints. The largest absolute interval boundary for the direct arm differences was 0.0314 for standardized moments and 0.0108 for probabilities, within margins of 0.04 and 0.02. Selected numbers below use the subject's approximate simultaneous 95% intervals from the 55-member comparison family.

| Endpoint | Predicted | M05–M06 estimate [interval] | Independent reference |
|---|---:|---:|---:|
| Issue mean | 0 | 0.0051 [−0.0078, 0.0181] | −0.0005 |
| Issue second moment | 1 | 0.9944 [0.9760, 1.0127] | 0.9974 |
| Spatial cross moment at 8 m | 0.5536 | 0.5470 [0.5323, 0.5617] | 0.5531 |
| Spatial cross moment at 16 m | −0.1000 | −0.0971 [−0.1101, −0.0841] | −0.1006 |
| Co-moving cross moment at 6 s | 0.3679 | 0.3677 [0.3539, 0.3814] | 0.3698 |
| Fixed-world cross moment at 6 s | 0.2688 | 0.2660 [0.2528, 0.2792] | 0.2702 |
| Co-moving correlation time (s) | 6 | 5.997 [5.777, 6.225] | 6.032 |
| Standardized 6 s innovation second moment | 1 | 0.9961 [0.9777, 1.0145] | 0.9905 |
| Nominal 90% known-state forecast coverage | 90% | 89.98% [89.60%, 90.37%] | 90.18% |

The unstandardized 6 s conditional variance is 0.864665 in latent units squared. All three normal CDF checks and the issue–innovation cross moment also met their gates. Each negative control contradicted its targeted prediction. The fixed-world 6 s cross moment rose to 0.3629 without advection, the co-moving moment rose to 0.6053 with the existing 12 s slow arm, and breaking issue/future case dependence reduced the co-moving moment to −0.0041. Halving the 90% interval width reduced coverage to 59.22%. These are matched synthetic process tests with finite-ensemble uncertainty. Real environmental dynamics, optical realizability and forecast calibration under mismatch remain open.

## Actual Isaac Sim verification

**NOT YET TESTABLE.** The source-level capability and readiness audits classify stochastic evolution as custom work. The retained runtime baseline contains nominal ROS camera and vehicle telemetry. The R4 geometry summary and receipt schema cover native depth, first-hit identity, pose and timing. T04 contains a fog-free provenance diagnostic. This inventory yields **zero admissible simulator burden-state realizations**. Static depth or first-hit data could verify a ray or sample coordinate for an independently evolved field. Those geometric endpoints contain no optical-burden measurement. [Capability audit](../../ISAAC_SIM_CAPABILITY_AUDIT_R1.md) · [M11 readiness](../../m11/ISAAC_SIM_READINESS.md) · [Retained R4 inventory](../retained-evidence.json) · [Geometry schema](../../static-isaac-receipt/receipt.schema.json) · [T04](../acquisition/provenance/README.md)

The missing interface is a **post-evaluation, simulator-owned scalar field sampler or volume readback** from an independently implemented evolution process. For each fresh realization it must expose the latent scalar or an independently qualified invertible proxy at the eight locked metre coordinates/epochs. The row needs realization/reset identity, native completed state revision and time, point and frame convention, scalar units and numeric uncertainty, plus source/asset/configuration and seed/innovation provenance. A bounded burden proxy needs invertibility, quantization and clipping checks over the scored range. The sampler can use native environmental update times qualified at the declared 0/2/6/12 s epochs, with a documented timing error budget for the spatial and temporal contrasts. Camera cadence and radiance are unnecessary. An echo of authored M05 fields would support delivery fidelity only. AC02 independent simulator agreement, AC11 physical stochastic validation, AC15 real paired-data validity, and the relevant forecast limits under AC19 remain open. M11-R1 retains conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL**, and INT-17 **OPEN / HOLD**. [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md) · [Director disposition](../../18_RESEARCH_ROADMAP.md)

## Evidence and reproduction

The evidence directory `/root/ore-ms-artifacts/m11-sil-t05.up6CUKNI` retains all four raw arrays, results with interval and negative-control ledgers, frozen input hashes, source inventory, run logs, and an independent scalar audit of all 55 intervals. A second run reproduced all five primary files byte for byte. Five new focused tests passed. Four historical M11 tests passed and the fusion accounting test skipped because its regenerated decision CSV was unavailable. Both frozen M05/M06 package and plan checksums verified. The evidence seal excludes installed dependencies. `SHA256SUMS.txt` has SHA-256 `e8d49d2f0f3f3d19d5a0a9043449a1c8888c632262904e68926e282eb77c95fc`.

From the repository root with CPython 3.12.3 and the [M11 dependency pins](../../m11/requirements.txt) installed, use an unused output path.

```sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
t05=ore-ms/ore-ms-research/physics-sil/stochastic
python3 -m unittest discover -s "$t05" -v
python3 "$t05/run.py" /path/to/new-evidence
```
