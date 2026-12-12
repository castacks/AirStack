# T70 focused TIDE diagnosis

12 December 2026 UTC · baseline 3c652657a · one offline pass. **T71 CONFIGURATION READY FOR PD REVIEW.** T69 remains **PILOT NUMERICALLY INVALID**. The proposed T71 correction targets resolution margin while preserving the published forcing and Schmidt number. It offers no guarantee that the stationarity gate will pass.

## Preservation and provenance

Before analysis, copied the T69 manifest, terminal checkpoint, all 182 admitted frames, native per-step and opportunity ledger, audits, telemetry, configuration and companion files from OSMO workflow `airstack-dev-368` to the [T69 Box archive](https://app.box.com/folder/446733148180). All 220 indexed files were re-read from Box and matched their original SHA-256. The index itself matched byte for byte and has SHA-256 `446003724e9e2e79a138ec287d19bb93c89d831435e970325fd615fef56499a8`. Verified at 21:56:13 UTC. The archive holds 221 objects and 63,512,805,813 bytes. No indexed artifact was missing. The OSMO originals were retained. Box storage survives workspace expiry. Administrative retention duration and independent restore rights were not confirmed.

The [offline diagnostic](diagnose.py) reads the verified native ledger. The supplementary diagnostic JSON, exact per-step derived CSV, and Box read-back receipt are preserved alongside their separate checksum index in the [T70 Box evidence folder](https://app.box.com/folder/446734641282). The raw archive contains every scheduled target and every resolution rejection.

## Resolution and Reynolds number

The ledger contains 23,345 accepted integration steps from t = 0.001964 to 50. There is no recorded state exactly at t = 0. The per-step K and ε come from the pinned publisher's FP64 spectral Parseval reductions, with half-spectrum weights and grid normalization. K = ½〈|u|²〉 and ε = 2ν Σ k² E_density. For each recorded step use u_rms = √(2K/3), λ = √(15ν u_rms²/ε), and Re_λ = u_rms λ/ν = (2K/3)√(15/(νε)). This is the isotropic Taylor-scale diagnostic computed from native exact-k reductions. The publisher's final Re_λ = 82.4 instead integrates the time-averaged, truncated radial shell spectrum and forms a ratio from that summary. The two estimators have different support and averaging. Track both consistently across runs and avoid assigning the early maximum to an equilibrated regime.

| Native step quantity | Full min / median / max | t=30–50 p05 / median / p95 |
|---|---:|---:|
| K | 0.3776 / 0.5349 / 0.7349 | 0.4078 / 0.5443 / 0.6396 |
| ε | 0.03900 / 0.08470 / 0.20139 | 0.06343 / 0.08384 / 0.11402 |
| k_maxη and k_maxη_B | 1.28893 / 1.60054 / 1.94293 | 1.48590 / 1.60462 / 1.72054 |
| Re_λ | 57.98 / 102.62 / 204.81 | 85.34 / 102.21 / 115.11 |

Here k_max = 85, η = (ν³/ε)^(1/4), and η_B = η at Sc=1. The sampling minimum was 1.48069. Resolution passed on 79.84% of sampling steps and 82.18% of sampling time using right-endpoint duration weights. The locked criterion uses step counts. A2 = 99.852%, A4 had zero upticks, and D1–D4 and both integrated budgets passed. The failure is in the frequency of instantaneous under-resolution.

The threshold is ε ≤ ν³(85/1.5)^4 = 0.109794 at ν = 0.0022. The 95th percentile is 0.114020 by steps and 0.113444 by duration. The step-based target needs about **3.71% less ε at p95** or a **1.27% viscosity increase** at fixed ε. Matching the observed maximum alone would need ν = 0.002238 and gives little protection against another realization. The values below are algebraic sensitivities with K and the ε trajectory held fixed before the indicated ε scaling. These are neither estimates of a new solver run nor independent probabilities.

| Equal ν=κ | Ceiling headroom vs T69 p95 / maximum ε | Admitted steps at +0% / +10% / +20% ε |
|---|---:|---:|
| 0.00220 | −3.71% / −5.05% | 79.84% / 61.85% / 56.34% |
| 0.00225 | 3.01% / 1.57% | 100% / 68.85% / 60.40% |
| 0.00230 | 10.03% / 8.49% | 100% / 95.04% / 66.31% |
| 0.00235 | 17.36% / 15.72% | 100% / 100% / 87.23% |
| **0.00240** | **25.02% / 23.27%** | **100% / 100% / 100%** |

- **Equal viscosity and diffusivity.** Raising both preserves Sc, the forcing process and the large-scale gradient. It damps small scales faster and can change scalar covariance and intermittency. At fixed K and ε, 0.0024 lowers Re_λ by 4.26%, giving median about 98, p05–p95 about 82–110 and a shell-summary analogue about 79. These are conditional regime checks. The realized K, ε and Re_λ must be measured.
- **OU variance.** A 5% reduction from 0.0725 to 0.068875 would leave k_max unchanged. If ε fell proportionally, the T69 p95 would fall to 0.10832, slightly below the cutoff and with little headroom. No proportional response is established. The change directly alters energy injection and can change integral-scale variance, intermittency and Re_λ. It confounds the intended diffusion correction.
- **Window alone.** The latter half of T69 had no frame rejections, while half-variance rose strongly near the end. Selecting this interval would favor quieter dissipation and would not demonstrate stationarity or a reproducible margin. Keep the original T69 decision and use a prospective window for T71.

## Stationarity and dependence

The turnover reference is 1.801917 and the OU correlation time is 2.0 solver units or 1.11 turnovers. The latter is a forcing parameter. The temporal autocorrelations below are estimates from measured observables, not the OU parameter. Interpolate the native diagnostic traces onto a regular 0.05 T_L grid for correlation only. Integrate the normalized ACF over its initial positive lobe using the half-weight at zero. The effective count is window length divided by twice the integral time and is descriptive under a stationarity assumption. Sensitivity includes fixed lag cutoffs of 1, 2 and 3 T_L, linear detrending, and 600 circular block resamples at lengths 2 and 4 T_L. Circular resampling assumes approximate stationarity and can shorten apparent correlation when blocks break long excursions. Intervals are sensitivity ranges, with no calibrated coverage claim for this single, potentially nonstationary history.

| Observable | Positive-lobe time on 10–50 / 30–50 | 30–50 range over fixed cutoffs | 30–50 90% resampling range, 4 T_L blocks | 30–50 heuristic effective count |
|---|---:|---:|---:|---:|
| K | 2.99 / 3.29 | 1.69–3.29 | 1.01–3.07 | 3.0 |
| Scalar half-variance | 2.41 / 2.13 | 1.47–2.08 | 0.73–2.17 | 4.7 |
| Energy dissipation | 3.30 / 3.71 | 1.71–3.62 | 0.86–3.01 | 2.7 |
| Energy injection | 1.63 / 1.98 | 1.29–1.87 | 0.56–2.32 | 5.1 |
| Scalar production | 2.30 / 2.45 | 1.60–2.38 | 0.68–2.55 | 4.1 |
| Scalar diffusion | 2.42 / 1.66 | 1.33–1.66 | 0.85–2.42 | 6.0 |

Times above are solver units. Detrending on 30–50 reduces the K and ε estimates to 1.87 and 1.57 and changes the scalar half-variance estimate to 1.99. The 2 T_L bootstrap windows tend to further shorten the upper bounds. The first five-unit block shows scalar half-variance building from near zero with production above diffusion. On 30–45 its block means are 1.000, 0.789 and 0.846, followed by 1.772 on 45–50. In that last block scalar production increased to 0.728 and exceeded diffusion at 0.489. K fell from 0.635 on 30–35 to 0.436 on 40–45 before recovering to 0.493. Energy dissipation fell from 0.110 to 0.0655 across the sampling blocks. These coherent budget changes demonstrate excursions and clear initial equilibration. The late changes could contain carryover drift or a low-frequency stationary excursion. About three to five effective K or scalar samples in the locked window cannot distinguish those explanations reliably.

| Block width in T_L | Complete blocks | Max K deviation | Max half-variance deviation |
|---|---:|---:|---:|
| 1.00 | 11 | 23.35% | 94.53% |
| 2.00 | 5 | 20.21% | 30.43% |
| 2.77, locked five solver units | 4 | 19.14% | 60.84% |
| 5.55 | 2 | 12.78% | 18.80% |

Blocks start at 30, omit an incomplete tail and compare to the same time-weighted 30–50 mean. Block length and endpoint inclusion both influence results. Even averaging into two ten-unit blocks exceeds 10%. None of this supports relaxing the original gate.

## Export survivorship

Of 222 targets, 182 were admitted and 40 rejected. The rejects occurred in two consecutive runs of 15 and 25 targets. Sampling-block rejection counts were 31/56, 9/55, 0/56 and 0/55. Among adjacent admitted frames, 179 gaps were one scheduled interval, one was 16 and one was 26. The longest realized gap was 2.34357 solver units (~1.30 T_L). Native adaptive first-crossing lateness was at most 0.002363 solver units, much smaller than the missing intervals.

Rejection is exactly the ε threshold on these targets. Mean ε was 0.11238 on rejected and 0.07981 on admitted targets, with point-biserial r = 0.649. Rejection also tracked early sampling time (r = −0.521). Rejected scalar half-variance averaged 0.940 versus 1.134 admitted (r = −0.171, within five-unit blocks −0.040). The scalar gradient intensity 〈|∇θ|²〉, recovered as the native diffusion sink divided by κ, averaged 202.35 versus 179.37 (r = 0.210, within blocks 0.118). Associations are descriptive and serially dependent. These differences indicate survivorship bias conditional on flow state, with broad time dependence explaining part of the scalar associations. The two rejection runs are not 40 independent missing events. Keep all targets and actual timestamps, flag missed pairs and score only predeclared valid support. Do not interpolate rejected frames or reindex admitted frames onto a uniform 0.05 T_L clock.

## Connection to M05–M08

Use qualified trajectories to measure spatial covariance and subvolume heterogeneity, temporal dependence and intermittency, and concentration-conditioned transitions on declared issue/target pairs. ν and κ affect velocity and scalar cutoff scales and can affect those observables even at fixed Sc. Resolution filtering also changes their sampled distribution. Estimate integrated concentration along rays only after independently justifying physical length and time mappings, a nonnegative concentration interpretation for the signed scalar fluctuation, and the concentration-to-extinction transfer. For spatially constant band extinction per unit concentration, the calibrated optical-depth contribution is proportional to ∫ concentration ds and transmittance is exp(−optical depth). The forward model still needs band coefficients and, for LWIR, the temperature/emission and surface terms. Preserve M05 stochastic evolution, M06 geometry/radiometry, M07 observation likelihood and M08 issue-time forecasts with appropriately separated targets. The frozen 10 m ray is a physical geometry contract. The periodic 2π solver box provides no physical mapping on its own. This run provides no physical optical calibration or perception validation. [M05 field model](../../m05/SCIENTIFIC_MODEL.md) · [M06 forward model](../../m06/SCIENTIFIC_MODEL.md) · [M07 data contract](../../m07/DATA_CONTRACT.md) · [M08 scoring protocol](../../m08/EXPERIMENT_PLAN.md)

## One prospective T71 configuration

- **Solver.** Publisher 256³ FP64 in the same (2π)³ box, cubic 2/3 dealiasing, RK3/Strang, CFL 0.4 and dt ≤ 0.005. Set ν = κ = 0.0024. Keep scalar gradient 1, Sc = 1 and all OU settings including variance 0.0725 and τ = 2.0. Use the reserved, unopened development velocity seed 670002, forcing seed 671236, and scalar seed 7. The distinct trajectory and viscosity change preclude a paired causal comparison against T69.
- **Windows and cadence.** Fix spin-up to solver time 40 and sampling on [40,60], about 22.2 and 11.1 T69 reference turnovers respectively. Measure the new native T_L at the first integrated state at or after 40 and freeze 0.05 T_L targets. The additional 10 solver units provide about five T69 turnover times for transients to decay, with no claim that this is sufficient. No retrospective shifts or extensions.
- **Gates.** Keep all D1–D4, A2/A4 and finite-state checks, the ≥95% stepwise k_maxη and k_maxη_B ≥1.5 criterion, the frozen per-frame admission threshold, and both ≤10% integrated balance errors. Predeclare four five-unit blocks on [40,60] and the same ≤10% K and half-variance deviation limits. Require zero rejected/missing scheduled frames for uniform-cadence forecasting use, in addition to the numerical gates. Verify step, opportunity and admitted-frame cursors, actual first-crossing timestamps, hashes and terminal state. A failed history is retained with its disposition and is ineligible for that forecasting use.
- **Runtime and storage.** At T69 throughput, t=60 projects to about 2 h 16 min, with a planning range of roughly 2¼–3 h if step sizes and write rates are comparable. Reserve at least 100 GB private scratch for one raw copy, checkpoint and overhead if T_L is at least 1.5. At that reference the 267 five-channel frames require about 89.6 GB before overhead. Check exact footprint from the measured reference before export. Preserve the 18 GiB initial free VRAM and 55% allocator cap. Stop on a numerical guard, unsafe remaining storage, allocation cutoff or the existing six-hour attempt/eight-hour overall ceilings. Reserve restoration time within the allocation. Never adjust parameters or create a replacement trajectory in response to the output.
- **Separation.** Use the entire T71 development history solely for engineering and model development. No random splitting of adjacent frames or spatial tiles into purported independent evaluation. Later independent evaluation needs approved, disjoint cold-start velocity and forcing histories and sealed scoring after the model and window are locked. Optical and physical evaluation needs its own independently measured targets.

No fallback is recommended. The data justify review of this small 256³ adjustment. They cannot certify future resolution or stationarity, and do not justify escalating to 512³.
