# T89 protocol

Baseline `a2383880c32d65f705f999746cbb88fe6a6a2602`. Run one synthetic
qualification on the existing co-located center ray. Preserve its 10 m
target range, material, illumination and nominal fog burden 0.5. Evaluate
limiting diagnostic burdens 0 and 1 on the same ray. These are numerical
likelihood checks with no candidate exposures.

PF1's focal length and raster are fixed by the frozen frontend. Increase
only the target half-width and half-height to 0.60 m. The nearest off-axis
ray intersects the 10 m plane 0.50 m from center and the second at 1.0 m.
The 0.10 m margin preserves a centered 3 × 3 target cluster away from edge
ties. A centered symmetric three-by-three square supplies at least four
distinct connected rays without changing detector settings or the path.
Expect 35 common rays, 9 target hits and 26 background hits. Check exact
mask agreement with the independent plane formula and slant error ≤1e−12 m.

Use the T87 spectral quadrature as fixed input. Recompute signals by scalar
spectral sums and compute the NETD derivative by a centered 0.002 K
difference. Require relative agreement ≤1e−9 for mean and ≤1e−7 for noise.
Integrate shot-plus-read and thermal noise over native code bins including
rails. Require probability sum within 1e−12 and the zero-shot limit to agree
with Gaussian read noise within 1e−12. Use the T88 fixed code conversion.
Compare with the unchanged M07 matched reduced-order likelihood. The
frozen five-sigma residual threshold is a diagnostic, alongside agreement
of the conditional signal and noise laws. Check T87 seed 8701 with no
fitting or post-result fixture edits. The M07 matched-label execution is an
isolated counterfactual, with no authority to admit the issue.

Check geometry independently and stop after the M07 boundary if the
likelihood fails. In that case do not issue an M09/M08 forecast, construct a
candidate receipt, or run later stages against substituted observations.
The [T88 receipt](../tide-t88/receipt.json) retains the previously verified
frozen admission and fallback controls.
