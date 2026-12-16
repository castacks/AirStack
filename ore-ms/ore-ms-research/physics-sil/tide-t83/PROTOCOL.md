# T83 prospective protocol

Baseline `a06c5f913b85ed208ff502e7128ef2d56dee531e`. Reuse T81's fixed
matched detector codes, missing codes and unknown-range guard. Use the T82
normalization and illustrative R1 scales. No calibration, score competition,
physical experiments or additional datasets.

- Fixed R1 uses $(\lambda_0,\beta,\alpha)=(1/6,0.4,0.5)$.
  Include frozen C00's original 2,048-path bank as the reference policy
  and a numerically paired C00 with the new coherent integration nodes.
- On $t\in[-1,1]$ use $\lambda_0=1/6-0.05t$ and $\beta=0.4+0.35t$.
  The rate-only condition fixes $\alpha=0.5$. The linked-spectrum condition
  sets $\alpha=0.5+0.45t$. The negative rate relationship illustrates
  the T82 weak direction. The linked spectrum is a stress assumption
  with no evidence-based prior interpretation. The illustrative prior
  on $t$ is uniform with midpoint quadrature orders 3, 5 and 9. Report
  finite-set envelopes over nine midpoints plus the two endpoints of each
  curve. They are sampled admissible-set bounds without probability mass
  or an exhaustive enclosure claim.
- Use shared antithetic normal draws in coherent 9-coordinate state
  and four innovation steps, with PCG64 seeds 83031 and 83032. Each
  component uses 8,192 draws per stream, with nested prefixes of 4,096.
  Use seed 83031 for the primary comparison and seed 83032 as an
  independent numerical reference. No parameter draw changes within a
  path. Reuse the frozen logistic midpoint burden, M07 admitted-channel
  likelihood and M08 status, flags, ESS gate, marginal compression and
  event thresholds. Report uncompressed joint burden moments and
  mixture quantiles separately from serialized M08 marginals.
- Use the law of total covariance across fixed parameter nodes. Report
  mean, variance, 2.5%, 50%, 97.5% quantiles and cross-horizon covariance,
  with RSS-free numerical diagnostics. For materiality use 0.002 in
  burden mean, 0.0001 in burden variance, 0.01 in burden quantiles and
  0.02 in transmission event probability. Flag effects only when they
  exceed both their threshold and the maximum same-metric discrepancy
  across seed and draw-count contrasts, plus the order-5 versus order-9
  contrast for mixtures. Report integration discrepancies and isolated
  between-parameter terms even when they do not meet materiality.
  Any actual status or flags change is reported directly. Frozen M08
  exposes event probabilities but has no event-action probability policy.
- Check posterior mass and fixed-parameter recovery, covariance and
  quantiles against independent direct calculations. Measure bounded
  cost with one BLAS thread, excluding import and figure rendering.
  Treat timings as descriptive. The mixture laws are illustrative.
