# T47 preregistration · fixed-point tail persistence symmetry

Prospective lock dated 8 December 2026 UTC. One endpoint, one station and
one lag. No confirmatory PALM samples were opened during design. The
published D12 case and T33–T35 records inform the choice of geometry and
time support. They supply no confirmatory realization.

## Hypothesis and reference

**Physical hypothesis.** In a steady elevated D12-equivalent neutral plume
at the specified far probe, the population median across independent
realizations of upper-minus-lower decile persistence is within **±10
percentage points** at 25 ms. The frozen M05 stationary Gaussian
optical-burden latent predicts exactly zero. At any two fixed-point times
the centered joint Gaussian law is invariant under simultaneous sign
reversal. This exchanges lower- and upper-decile events. The pointwise
logistic burden map preserves ranks. This prediction therefore holds
without fitting M05 amplitude, transport or time constant and survives
any common strictly increasing scalar transformation at the probe.
The research margin corresponds to at most ten extra retentions per
100 tail issues of either sign. It is fixed for this bounded comparison.
The implication also applies to the shared pointwise latent dynamics
used by M08. A path average or detector measurement uses a different
observation operator. [Frozen M05 model](../../m05/SCIENTIFIC_MODEL.md) · [Frozen M08 target](../../m08/SCIENTIFIC_MODEL.md)

The reference is the native `s_yz` scalar of an independent LES at
`(x,y,z) = (3.198046875, 0.39921875, 0.15234375) m` in the D12 domain
frame, a steady 12.5 mm source at `z_s/δ = 0.19`, with the same source
position, neutral forcing, boundaries, native grid/filter, scalar
numerics and output cell support as the retained D12 case. Use metadata
to verify the target cell, with no recentering on a measured plume maximum
or spatial interpolation. Record original concentration label and
encoding, native simulation seconds, solver/version, setup, spin-up,
emission, forcing and restart pedigree. A matched archive export at
provenance-linked native cell/time support is sufficient. No optical conversion
is assumed. [D12 coordinates and context](../d12-width-forecast/model.json)

For realization `i`, let `R` be the within-run midrank percentile of
the scalar, using one pooled marginal over selected issue and future
values. Define

```text
p_hi = count(R_issue > .90 and R_future > .90) / count(R_issue > .90)
p_lo = count(R_issue < .10 and R_future < .10) / count(R_issue < .10)
D_i  = 100 * (p_hi - p_lo)   [percentage points]
```

This is a statistic of the joint ranks. The marginal values serve only
to define ranks at the fixed scoring support. It issues no forecast and
scores no label against an issue-time prediction. It can distinguish a
centrally symmetric Gaussian dependence structure from preferential
persistence of either tail even when second moments agree. It cannot
distinguish the frozen model from all symmetric alternatives.

## Admission and sampling lock

1. **Enrollment.** Use the first six eligible, previously unexposed
   histories in the author-provided run-ledger order, frozen before
   opening scalar payloads. Require the same D12-equivalent case and
   distinct, independently evolved turbulence histories. Bind each to
   its own documented initial field/forcing history and spin-up. Reject
   common turbulent restart lineage, overlapping or copied velocity
   histories, time sections of one run, repeated deterministic reruns
   and different source geometries. Keep metadata failures in the
   enrollment record. If one of the six chosen histories later fails
   a numeric or dependence gate, report inconclusive without replacing it.
2. **Source and support.** One contiguous 600 s window per history starts
   at the first 50 ms boundary on or after the author-declared end of
   equilibration, with the source already on and forcing constant.
   Lock that boundary from the log, before scalar reads. Authoritative
   source and flow metadata and a fixed filter/clock are eligibility
   evidence. Flag observed drift as a diagnostic and retain it. Do not
   detrend, trim, align by signal features or select another window.
   Byte hashes and native timestamps must bind the point export.
3. **Pair roster.** Issue at `t0 + j × 50 ms`, `j = 0, …, 11999`,
   and target at issue +25 ms. Choose the nearest distinct native
   time within ±0.75 ms of each grid point, breaking exact ties toward
   the earlier sample. Thus realized lags are in [23.5, 26.5] ms.
   Require the entire 12,000-pair roster with no timestamp reuse,
   duplicated times, gaps at enrolled endpoints, fill values, censoring,
   quantization pileup at a tail threshold or unknown temporal averaging.
   Compute ranks as `(average_rank − 0.5)/N`. Require at least 1,000
   issue cases in each tail and at least 20 issues per tail in each
   of the three fixed 200 s thirds. Require mean tail retention
   `(p_hi+p_lo)/2 ≥ 0.20` in each run as an informativeness check
   against independent rank draws (0.10). These failures yield
   inconclusive support for symmetry. They remain separately visible.
4. **Independence unit and sufficiency.** The unit of replication is an
   independently evolved run. The six order statistics form the
   distribution-free min/max interval for the median with coverage at
   least `1−2×(1/2)^6 = 96.875%` if the run-level quantities were
   known and the runs were independent draws from the specified regime.
   Five reach only 93.75%. Six is the minimum for this fixed two-sided
   design. Clusters within a run inform its estimation error. They do
   not increase the number of runs. The 600 s budget yields roughly
   1,200 issue cases per tail and at least 30 longest blocks. Under
   independent pairs and worst-case Bernoulli variances the approximate
   standard error of `D_i` is 2.04 percentage points. Dependence can
   widen it. Duration and count alone do not guarantee precision.

## Uncertainty, controls and verdict

- For each run estimate `D_i` and two **99.8333%** percentile
  intervals, using 60,000 fixed-seed whole-block resamples at each of
  10 and 20 s. Use 60 or 30 nonoverlapping consecutive blocks,
  respectively, assigning complete pairs by issue time. Resample the same number of blocks with replacement.
  Keep issue and future paired and recompute the pooled midranks in
  every draw. Use NumPy PCG64 seeds `26004700 + 10*i + b` for runs
  `i = 1, …, 6` in sealed order and scales `b = 1, 2`, and linear
  percentile interpolation at `100/(2*600)` and its complement.
  Preserve bootstrap support, lag and tail count ledgers. Use the hull
  of the two intervals as `[L_i,U_i]`. Under stated block assumptions
  the 1% within-history family error budget and the 3.125% order
  statistic error give nominal combined coverage of at least 95.875%.
  The exact coverage statement applies to the order statistics with
  true run-level effects. Bootstrap coverage is approximate.
- **Dependence gates.** Record, per run, drift plots or tables for
  the three fixed 200 s thirds, and 1 s counts for issue and retained
  upper and lower tail cases. Center and difference the two retention
  scores using each run's pooled conditional probability to form the
  600-value series at 1 s spacing
  `(UU - p_hi*U)/mean(U) - (LL - p_lo*L)/mean(L)`
  where letters denote 1 s counts. Require finite nonzero variance
  and absolute sample autocorrelation ≤0.15 at integer lags 20–60 s.
  Require both interval endpoints stable to within 3 percentage points
  between block scales and no undefined draws. Treat unresolved slow
  dependence as inconclusive. These are screening checks on the
  block approximation and do not establish independence of the
  histories. Report each run's 10 s and 20 s interval and avoid
  pooling away opposite signs.
- **Controls before unblinding.** The scorer must return `D = 0` on a
  Gaussian-symmetry control (use deterministic joint pairs with their
  exact sign-reflected copies, equal marginal tail counts and nonzero
  tail retention). Reflection of a separate skewed joint table must
  reverse the sign of `D`. A deterministic 1,000-pair count fixture
  over low/middle/high ranks with rows `[10,90,0]`,
  `[90,660,50]`, `[0,50,50]` must give +40 percentage points
  when each bin contains the indicated number of distinct ranks. A
  strictly increasing transform must preserve the result. A deliberate
  duplicate timestamp or shared-history manifest must fail admission.
  An independent auditor recomputes the pair roster, counts, guard
  and verdict from the original export and hashed analysis manifest.
  These controls qualify the scorer and entry rules.
- **Decision.** Form `I = [min_i L_i, max_i U_i]`, the conservative
  interval covering the order-statistic limits. **PASS** if all gates
  hold and all of `I` lies strictly inside `(-10,+10)` percentage
  points. This supports approximate tail-persistence symmetry for the
  stated regime, support, location and lag. **FAIL** if all gates hold
  and `I` lies wholly above +10 or wholly below −10. This provides
  replicated evidence against the frozen pointwise symmetry as an
  adequate surrogate for this LES regime. **INCONCLUSIVE** otherwise,
  including equality at a boundary, unavailable or insufficient
  data, mixed signs widening the median interval, a failed control,
  unsound cadence or unresolved dependence. Report why. No extra
  lag, second station, alternate quantile, model tuning or automatic
  retry follows.

## Execution and scope

Acquire only the six run ledgers and single-probe native series, with
their parent and export identities. The one-cell export permits bounded
offline CPU work in the existing Python/NumPy environment. A practical
scorer sorts each run's endpoints once and reuses that order with
integer bootstrap multiplicities for the exact weighted rank
calculation. Pin interpreter, libraries, code, hashes, roster and
budget before scoring. Publish each run's tail denominators, retained
counts, observed lag distribution, interval endpoints and control
results, including missing outcomes. No Kit, GPU or additional
infrastructure is required.

This protocol evaluates a structural implication of the stationary
latent model and does not score absolute covariance, material-frame
persistence, calibrated spectral transfer or M08 predictive coverage.
Laboratory transfer requires separate calibrated measurements. No frozen
model or acceptance threshold changes under T47.
