# RGB-D-assisted temporal pose graph

The T105 depth stream is operational simulated metric optical-axis depth.
The optical intervention affects RGB only. Each admitted ORB match uses
source pixel depth and intrinsics to form a 3D point. Cross-checked Hamming
matching supplies destination pixels. The frozen PnP RANSAC and LM policy
returns a directed metric transform from source optical coordinates to
destination optical coordinates. This is a pairwise SE(3) factor. Simulated
T105 reference poses enter only the separate evaluation.

Let `X_i` map optical coordinates at frame i to the first optical frame,
and let measured `M_ij` map frame i to frame j. The prediction is
`X_j⁻¹ X_i`. The factor error is the translation and rotation-vector
coordinates of `M_ij⁻¹ X_j⁻¹ X_i`, scaled by the fixed 0.04 m and 0.025 rad
values in the protocol. Huber IRLS uses the residual norm. The scales and
robust weights define a common geometric objective. They are not empirical
measurement covariance or forecast-derived weights.

## Gauge and marginalization

The state chart is translation and rotation vector in first-camera coordinates.
The first state is an exact datum and has no adjustable columns. For each
step, finite-difference Jacobians with common settings produce normal equations
`Hδ=-g`. The solver requires a numerically full-rank active system.
At eviction, form the normal equations of the current prior and all
actual factors touching the evicted node. For eliminated block e and
retained block r, use

```
H_reduced = H_rr - H_re H_ee^+ H_er
g_reduced = g_r  - H_re H_ee^+ g_e
```

Use a symmetric spectral solve in the positive subspace if the eliminated
block is singular and reject coupling or forcing in its numerical nullspace.
On first-pose eviction the datum already has no free columns, so incident
factor information transfers without an additional elimination. Retained
factors that do not touch the evictee remain explicit and are excluded
from the reduction. The previous prior and all consumed factors are
replaced once. In subsequent iterations the frozen prior keeps its matrix
and shifts its gradient from its recorded chart center by `H(x−x₀)`.
This procedure is exact for the linearized Gaussian system on the
observable subspace. It is a frozen local approximation to nonlinear
marginalization, with robust weights frozen when their factors are consumed.

The numerical fixtures compare full/reduced normal solutions and profiled
objectives with nonzero gradients, exercise a rank-deficient block,
and check exact gauge transfer and edge consumption. A feature-cache
fixture verifies that an evicted frame is inaccessible to later matching.
