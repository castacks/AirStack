# T75 independent DNS replication design and M05–M08 handoff

14 December 2026 UTC · **REPLICATION BLOCKED BY RESOURCES OR EVIDENCE**

The [locked T76 protocol](PROTOCOL.md) defines one independent history with two separate tests and no DNS execution in T75. T69 and T71 retain their failed dispositions. T72–T74 remain development-only. T74's primary finding supports band-dependent relaxation in T71 and establishes the candidate to be tested.

## Frozen transfer reference

The exact T71 reference in the native ledger is step 17648 at solver time 40.000400880939516, with L_int/u_rms = **2.201621443856313** solver units per turnover. T74 did not fit a local turnover clock. The authorized T76 design measures the same velocity statistic once at its own spin-up boundary, before scalar scoring, so it can express the same fixed transfer parameters in its native time. Both tiers use that one reference for all targets and lags. [T71 archived reference](../tide-t71/README.md)

| Quantity | T74 solver units | Frozen turnover representation |
|---|---:|---:|
| S, common relaxation | 0.8773895585 | 0.3985197187 turnovers |
| ST, n=0–2 | 3.6619618716 | 1.6633022366 turnovers |
| ST, n=3–15 | 0.3897053171 | 0.1770083218 turnovers |
| Signed phase speed | 0.0395 periods per solver unit | 0.0869640470 periods per turnover |
| Added-band holdout energy fraction | 23.3% | 23.3% |

Tier 1 freezes the spectral powers, point and segment means, DC centering and CRPS scale in the [numerical receipt](receipt.json). Tier 2 fits the two models to the designated development data using the T74 calibration rule and compares them on the common holdout. The two tiers answer whether the actual T74 parameters transfer and whether the structural distinction replicates after independent calibration.

## Scalar-only export and evidence boundary

The [CPU audit](scalar_export_audit.py) verifies the archived index and native ledger, verifies each of the 182 full-frame hashes, round-trips each complete FP32 scalar tensor with its original timestamp and frame ID, and compares every scalar cell by bit pattern. It recomputes the entire T74 receipt from those scalar-only reloads, including its disposition and all sensitivity results. This validates the archive-to-scalar data contract at the precision T74 actually used. It does not qualify an in-solver exporter or a different FP64-to-FP32 casting path.

The production implementation must retain the complete coupled FP64 internal state and the existing conversion used for archived theta. The preferred frame schema is one contiguous FP32 theta tensor in z,y,x order, exact native time and frame ID, with the schedule index, target time, step, payload hash and field layout attested by the ledger. Any file-size or dtype change requires verification against the bound. Preserve these independent audit inputs:

| Audit | Evidence carried by the reduced scheme |
|---|---|
| Divergence and pressure | Native per-step spectral divergence and finite-state ledger. Recompute spectral divergence from each full-state checkpoint. Retain full-state and pressure-residual witnesses required by D1–D4 at initialization and designated checkpoints. Archive the original qualified numerical fixture and record full-state spot checks from an independent auditor. |
| Conservation | Per-step kinetic and scalar energy, injection, dissipation, scalar production and diffusion derived directly from full solver fields, with exact dt. Integrate the signed balances independently. Recompute instantaneous terms at retained checkpoint witnesses. |
| Resolution and equilibration | Native resolution measures at every step and opportunity, shell spectra and dissipative tail summaries including A2/A4, and window summaries for K, scalar half-variance and production and diffusion. Check spectrum normalization and independently re-evaluate checkpoints. |
| Restart | Full complex128 velocity and scalar plus OU coefficients, RNGs, timestep and controller, grid and config, native ledgers, output counters and last durable commit. Compare uninterrupted and resumed outputs on a separately authorized qualification fixture that crosses an export target. Check that the next scalar file, step and SHA-256 agree and a partial write cannot duplicate or skip a target. |

This evidence supports independent audit of global ledgers and stress points. A continuous independent reconstruction of the velocity field or pressure at every scalar-frame time would require those fields and lies outside this design. The archive round trip exercises no live solver or checkpoint continuation.

## Resource envelope and entry conditions

At **03:16:48 UTC**, the OSMO CLI reported `airstack-dev-370` RUNNING, UUID `e5f8122f472249898990b3c78687e713`, started `2026-12-13T17:56:52.115032Z` with an 86,400 s timeout. The scheduled deadline is **2026-12-14 17:56:52 UTC**, leaving **14 h 40 min** at observation. The workspace spec requests 10 CPUs, 48 GiB RAM, 500 GiB storage and one GPU. The local RTX PRO 5000 had 45,803 MiB free of 48,935 MiB, with Kit using 2,564 MiB. GPU occupancy is a snapshot, and the active Isaac session prevents treating the GPU as reserved for DNS. The backing scratch filesystem showed 4,105,290,563,584 free bytes. Box reported 697,612,921,442 bytes free. Scratch and archive capacity are observations, with no job-specific reservation. [Workspace and preservation receipt](../../dashboard/OBSERVATIONS.md)

The 1201-frame budget uses a 68,000,000-byte cap per scalar file, seven full-state checkpoints at the measured T71 size of 947,328,213 bytes each, and 8 GB for diagnostic evidence, index, staging and retries. This totals **96,299,297,491 bytes**. A 100 GB private reservation leaves room for checkpoint overhead. Hard-cap checkpoint objects at 1 GB each with a 96,668,000,000-byte budget after that substitution. Retain all evidence through archive read-back before releasing scratch. Full five-field frames at 335,546,401 bytes each would alone require 402,991,227,601 bytes at the same cadence. Each scalar-only frame measured 67,110,427 bytes versus 335,546,401 bytes for the five-field archive. Across 182 frames the totals were 12,214,097,714 and 61,069,444,982 bytes respectively. These measurements include Torch container overhead.

At 1.5–3.0 solver units per turnover, the planned end is near solver time 150–240. T71's 26,760 steps to t=60 and elapsed 2 h 6 min 56 s imply roughly 66,900–107,040 steps and 5.3–8.5 h if that performance carries. At the T68 engineering median of 0.327 s per step, 120,000 steps take 10.9 h before I/O. Treat both estimates as planning data. Reserve 12 h for compute and I/O, 2 h for copying and re-reading up to 100 GB, and a further 1 h margin. The 2 h transfer window assumes at least 30 MB/s sustained each way and needs a preflight. Even at observation, the current workflow lacked the full prospective 15 h window.

T76 release requires all of the following:

1. Separate Program Director authorization, a scheduler-confirmed eligible exclusive GPU with ≥18 GiB free on the assigned UUID and the approved 55% allocator cap. Isaac Sim and PX4 remain undisturbed.
2. At least 15 h of verified workflow and storage lifetime at launch. Reserve 100 GB private scratch and 100 GB archive capacity, qualify upload/read-back throughput, preserve the manifest and source pins before launch, and establish a durable destination for failure evidence.
3. Review and qualify the actual reduced-field exporter and output cursor in a separately authorized engineering fixture. Require unchanged integrator hashes, native first-crossing and frame parity, ledger/checkpoint/witness association and full-state restart parity. Reject schema or audit gaps before DNS.
4. Bind the chosen seeds, manifest, analysis implementation and preregistered decision rules in a release receipt. Check seed nonuse and freeze any scoring implementation before exposing target scalar outcomes.

The archived T71 terminal checkpoint still matches its recorded SHA-256 by full Box read-back. The active PX4 ULog remains unresolved. No checkpoint was resumed and no workflow or simulator state was changed.

## Exit ramp

- **Both tiers pass with valid numerics, stationarity screening and adequate precision.** Provisionally close this one-history selection loop. Propose a separate M05 candidate with amplitudes on n=0–2 and n=3–15, shared transport phase and two band relaxation parameters. For each Fourier component use co-moving Gaussian OU decay and innovation variance equal to stationary mode power times 1−exp(−2Δt/τ_band). Preserve real-field conjugacy and the original support/weights for the low band. Keep phase and scale uncertainty explicit. This is a candidate for a separate revision decision.
- **M07 likelihood handoff.** Keep the observation likelihood and nuisance assumptions frozen for the first comparison. Add coefficients to the latent prior only in a separately versioned candidate. Verify whether geometry- and sensor-constrained data identify those added coefficients or only effective path burden. Test the posterior on held-out paired observations, with calibration, identifiability and mismatch checks.
- **M08 forecast handoff.** Propagate each band with its own decay and apply the exact path operator before evaluating exceedance and uncertainty. Requalify posterior route-integrated scores, calibration, lead time, numerical replay, and sensitivity to path length and direction. Latent signed DNS theta does not calibrate extinction, physical clock or spatial scale. Eventual RGB/LWIR and M12 claims need independently measured wavelength-dependent transmission, controlled medium and path geometry, sensor response and radiance references, timing/exposure calibration and safely qualified paired observations.
- **Tier 1 misses with Tier 2 support.** Classify the failing endpoints as frozen parameter transfer, including scale, phase, or spectral amplitude as indicated by the diagnostic residuals. **Tier 2 misses with adequate quality.** Classify a structural or spectral-replication failure and identify the failed threshold. **Numerical or precision gates miss.** Report the failed gate and treat the affected model decision as unqualified. This design authorizes no ongoing run sequence.

## Reproduce the offline receipt

From this folder in the same CPU Python environment as T74, using the archived T71 run directory with index, ledger and all 182 frames:

```bash
PYTHONDONTWRITEBYTECODE=1 CUDA_VISIBLE_DEVICES='' OPENBLAS_NUM_THREADS=1 python3 scalar_export_audit.py RUN receipt.json
```
