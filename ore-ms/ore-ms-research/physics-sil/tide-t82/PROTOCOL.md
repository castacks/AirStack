# T82 prospective analytical and quadrature protocol

Baseline `afd0c8242217d09a8c99fe12fccc8720158d6f90`. Use CPU-only
population covariance calculations and deterministic Gaussian integration
at issue and each forecast horizon. No additional stochastic histories,
simulation runs, observations or dataset acquisition. T81 issue codes
and T80 model settings are fixed. The existing T81 verification may be
replayed as a regression.

- Use the T80 domain (64 m), velocity (1 m/s), DC power (0.2) and unit
  stationary variance. Let $\alpha\in[0,1]$ mix the original and extended
  modal powers linearly in the non-DC budget. The four factorial arms use
  $\lambda_0=1/6$ s⁻¹, $\beta\in\{0,0.4\}$ m²ᐟ³/s, and
  $\alpha\in\{0,1\}$. Information uses the interior point $(1/6,0.4,0.5)$
  and parameter scales $(1/6,0.4,1)$. Repeat with $\alpha$ held known.
- Compare the frozen forward 10 m average, point at 5 m plus 10 m,
  centered 4 m plus 10 m, and 10 m plus centered 24 m. All centers
  are 5 m. Observe at 0, 1, 2, 4, 8 and 16 s with known advection,
  and calculate information for one block and 64 independent blocks.
  Use normalized noise standard deviations 0.15 and 0.30. Within a
  timestamp use same-support correlation scenarios 0 and 0.5 (effective
  shared component). Between timestamps use independent errors. A point
  inside the ray shares a possible readout/nuisance component even though
  its geometric overlap has zero measure. Include noise-scale sensitivity
  at 0.15 and 0.30 by adding log noise SD as a nuisance column.
- Rank threshold $10^{-9}$ relative to the largest whitened Jacobian
  singular value. Practical resolution requires the one-standard-error
  bound for each scaled target to be below one for 64 blocks. Report
  Fisher condition number, parameter correlations and weakest scaled
  direction. This is a local design rule and optimistic lower bound.
  Use normalized averages for the primary comparison and verify the
  equivalent integral-unit noise transformation.
- Use expected Gaussian negative log likelihood (KL) over a fixed grid
  with $\lambda_0=(0.10, 0.13333333333333333, 1/6, 0.20, 0.23333333333333334)$,
  $\beta=(0,0.2,0.4,0.6,0.8)$ and $\alpha=(0,0.25,0.5,0.75,1)$.
  Test all four factorial generating covariances plus T79 Gaussian sweeping
  at 0.8 m/s with original powers and zero mode relaxing at $1/6$ s⁻¹.
  Report the grid optimum and subset within twice 64 times KL difference
  of 3.84 (descriptive near-optimum set, without a confidence-level claim).
- Compute nonlinear means, variances, quantiles, weights/ESS, persistence,
  transmission threshold probabilities and expected burden CRPS with T81
  midpoint burden and the unchanged frozen issue forecast policy. Use fixed
  matched and missing rows from the T81 synthetic fixture plus known
  unknown-range abstention. Use 4,096 equally weighted deterministic
  Halton Gaussian quadrature nodes per marginal, indexed 1–4096
  for predictive integration and 4097–8192 for reference integration.
  Check 2,048-node prefixes. Share coordinates across arms. Use paired
  issue/future 18-dimensional nodes (four spectral pairs plus DC at issue,
  and an innovation vector via exact transition at each horizon). Aggregate
  separately at each horizon, with no assumption of coherent paths across
  the quadrature columns. Use C00 and C10 reference laws for CRPS, with
  separate integration blocks and the same fixed matched issue likelihood.
  Score compressed burden marginals and a frozen persistence comparator.
  Also vary one parameter at C11 at a time to $\lambda_0=0.20$,
  $\beta=0.20$ or $\alpha=0.75$ for finite forecast contrasts.
- Treat resolution as conditional on fixed support, declared observation
  noise, and the local scale. Treat forecast differences comparable to
  quadrature-prefix differences as numerically unresolved. Report all
  conditions. Physical sensor capability and empirical model ranking
  remain outside scope.
