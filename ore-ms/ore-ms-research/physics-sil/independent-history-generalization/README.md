# M11-SIL-T66 independent-history generalization and forecast relevance

10 December 2026 UTC · ORE-MS-EXP-PER-001 · predecessor 4d32ead8d.

**INDEPENDENT GENERALIZATION BLOCKED — NO UNEXPOSED HISTORIES**

The retained, revision-pinned TIDE release has 1,089 frames in eight histories of the matching scalar case. All eight histories were exposed in T50, T64 and T65. Zero qualified histories remain for a holdout. The task ended the empirical branch at this gate and delivered the physical-validation specification below. [Eligibility record](eligibility.json) · [Independent audit](independent-audit.json)

## Evidence boundary

One metadata-only inspection used the T49 manifest, retained release attributes, native seed/time/resolution arrays, DOI datasheet and release code ZIP. The native seed counts are 0/150, 1/150, 2/140, 3/143, 4/150, 5/102, 7/104 and 8/150 (seed/frames). The publisher benchmark's validation and test labels refer to seeds 7 and 8, both already exposed in this research. The other 1,081 frames remain part of those same eight histories. Neither unused frames nor spatial blocks can supply a withheld initialization and forcing lineage. The publisher's seed IDs are not relabeled, and a missing ID is not evidence of a released run. [Original T49 manifest](../public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json) · [T50 audit result](../tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md) · [T65 audit](../spatial-heterogeneity-decomposition/independent-audit.json)

The release contains one matching passive-scalar configuration, scalar_sc1_256_fp64. The separate stratified configuration describes active buoyancy. The scalar_grad2 solver configuration changes the production gradient and is outside the released configuration list. The matched release uses distinct velocity initializations and per-IC OU forcing conditional on a shared scalar initial condition. The Zarr exporter preserves the solver's **(z, y, x)** order. The locked +32 physical-x shift uses storage axis 2 and spans π/4 in native solver lengths. Verified first-frame resolutions exceed the 1.5 gate, but do not confer eligibility after history-level exposure. This boundary pertains to the retained release and does not make a claim about unreleased runs. The audit opened only metadata coordinates and no scalar payloads. [T64 native geometry and axis correction](../turbulence-evidence-bridge/README.md)

No training fit, holdout protocol, holdout statistics or uncertainty intervals were produced. Any future holdout test needs a newly authorized, unexposed roster with native support and independent lineage, then a prospective lock before scalar values are opened. Existing results remain T47 **BLOCKED**, T50 **INCONCLUSIVE** on its archived vertical shift, T64 **PHYSICAL TEST INCONCLUSIVE**, and T65 **MECHANISMS NOT IDENTIFIABLE**.

## What would connect spatial dependence to M08

For forecast horizon $h$, M08 averages 16 logistic-transformed samples over its declared 10 m longitudinal ray. Write $Y_{ih}=g(F_{ih})$ for the bounded sample, $B_h=n^{-1}\sum_i Y_{ih}$ and $\mathcal I_t$ for admissible issue evidence. The needed aggregate covariance is

$$
\operatorname{Cov}(B_s,B_h\mid\mathcal I_t)
=n^{-2}\sum_{i,j}\operatorname{Cov}(Y_{is},Y_{jh}\mid\mathcal I_t).
$$

Setting $s=h$ gives forecast burden variance. Setting $s=0$ identifies one part of the issue-to-future dependence. Conditioning on detector codes requires the observation likelihood and the joint field law across both rays. Cross-ray covariance alone does not determine that conditional law. Equal-time DNS snapshots can constrain selected scalar pair functions on native support. They contain no within-history issue-to-future record at the declared horizons, observed issue codes, qualified 10 m burden, or calibrated optical outcomes.

The mixed-fourth statistic concerns squared standardized scalar values. At symmetric margins, centered logistic responses are odd and their covariance depends on a different part of the joint law. Even a resolved amplitude-dependence discrepancy would leave the direction and magnitude of any logistic path variance change open. The threshold probabilities need the conditional burden distribution. Under the frozen transfer $T_\lambda=\exp[-L(\kappa_{0,\lambda}+a_\lambda B_h)]$, for $a_\lambda>0$,

$$
P(T_{\lambda,h}<c\mid\mathcal I_t)
=P\!\left(B_h>\frac{-\log(c)/L-\kappa_{0,\lambda}}{a_\lambda}\,\middle|\,\mathcal I_t\right).
$$

This equality concerns the frozen mapping. Physical attenuation must be validated by co-timed calibrated direct transmission. Forecast skill additionally requires forecasts sealed at issue and independently measured future outcomes. Use CRPS for the forecast distributions, Brier scores with event counts at the frozen RGB/LWIR cutoffs, and interval coverage with width. The separate horizon marginals provide model-based event probabilities. Joint ray dependence and measured forecast skill need their own evidence. [Frozen M08 targets and forecast representation](../../m08/SCIENTIFIC_MODEL.md)

## Physical-validation handoff

The smallest joint package has a repeatable scalar-and-transport recording, colocated instrumented rays, and independent direct transmission references. One physical capture configuration can supply both branches if it meets both support contracts. Keep two decisions.

| Branch | Mandatory measurement and provenance | Provisional implementation or design target |
|---|---|---|
| Mechanism qualification | Original scalar field or independently calibrated point/volume samples in declared native units (DNS perturbation in solver units, or tracer mass concentration in kg/m³). Record axes, origin, support, averaging kernels, periodicity where applicable, sample timing, uncertainty, calibration, and solver-resolution diagnostics. For exact T65 transfer require the same +32 physical-x native geometry and masks. A laboratory analogue needs an independently declared metric geometry and a separate test. Record original byte hashes, case, run IDs, velocity initialization, forcing seeds, checkpoint ancestry and exposure roster. Split model fitting and confirmation by complete histories before access to outcomes. | One registered plane or volume with enough resolved stationary anchors and their partners to estimate each prespecified regional moment. Carry the T65 partitions into a matched DNS replication. Use an instrument-only pilot to establish sensor footprint, dynamic range, dependence scale and usable support for a laboratory analogue. |
| Forecast qualification | Time-aligned geometry and calibrated issue detector codes with exposure/gain/rails/masks and issue receipts. Collect a scalar reference along the declared issue and future ray support and independent direct-beam incident and transmitted radiance for 550 nm and 11 µm, in matched radiance units with dimensionless transmission ratio. Independently qualify any scalar-to-burden mapping used to score $B_h$. Measure synchronized velocity in m/s along and around the paths, with spatial support and uncertainty sufficient to estimate displacement and shear. Preserve trigger, clock/epoch/reset, exposure start/end, transport map, calibration files, noise and response, independent reference clock check and label custody. | Start qualification with a horizontal 10 m ray, independent radiometric references on that same path, and +2 s and +6 s future captures with the issue event at 0 s. Those horizons are a bounded pilot subset of the frozen M08 support. Use finer native readout only where needed to bound integration and alignment errors. |
| Error budget and independence | Bound scalar calibration, path registration, synchronization/timebase drift, optical calibration and transport uncertainty before scoring. Carry shared error terms, covariance and censoring through the endpoint analysis. Use separate independently initialized or demonstrably independently forced histories, with no overlapping or shared restart lineage. If experimental repetitions share a condition or a common reference error, preserve those identities and propagate them. | Set numerical geometry, timing and calibration budgets from reference-only pilot data. Estimate required independent-history count from a prospectively chosen equivalence/discrepancy margin, between-history and measurement variance, and event prevalence. Freeze the count and analysis before opening holdout outcomes. The T62 and T63 synthetic planning counts supply no physical sample-size determination. |

**Mechanism decision.** Fit the regional means, scales and joint covariance and any rank transform on development histories alone. Seal their rules, predictions, primary support, fixed partition sensitivity and handling of missing regions. Evaluate held-out pooled moments against the sealed Gaussian-region prediction and report the residual with history-level uncertainty. Progress the explanation only if the prescribed equivalence interval is contained in a predeclared tolerance across required partitions and the predictor accounts for a resolved excess. A residual outside the tolerance on qualified independent support challenges the fitted explanation. A residual that tracks partition or calibration uncertainty leaves it unresolved. Develop and test separate histories even if the physical geometry is repeated.

**Forecast decision.** Seal forecasts and admission decisions using information available at issue. Compare frozen M08 with a separately authorized, prospectively specified candidate using the same admissible issue histories, targets and timestamps. Keep only histories that meet the preregistered measurement contract, account for all refusals and preserve the paired roster. Use independent-history paired uncertainty and identical outcome handling for both forecasts. A forecast gain requires a prespecified proper-score improvement with uncertainty clearing the declared margin on independently measured future outcomes. A materially worse paired result challenges forecast relevance at the tested support. A spatial mechanism result, a poor optical reference, or an interval spanning the forecast margin leaves physical forecast benefit unresolved.

A fresh lineage-qualified matched scalar roster is the entry requirement to resume this empirical branch. The handoff authorizes no acquisition, model fitting or forecast execution.

## Audit and traceability

The independent verifier reconstructs the released seed set from the original binary coordinate chunk, checks native support and the publisher's released configuration and by-IC split declarations, and reconciles the three exposure rosters. With the retained T64 C-Blosc loader environment, run from this directory.

    python3 -B audit.py /root/ore-ms-artifacts/t64/originals /root/ore-ms-artifacts/t65 | cmp - independent-audit.json

[Source hashes](sources.sha256) · [Scientific status](../../M11_SCIENTIFIC_STATUS.md) · [Requirements traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv)
