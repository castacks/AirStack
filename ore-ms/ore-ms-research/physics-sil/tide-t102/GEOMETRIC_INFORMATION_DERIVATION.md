# From image measurements to pose information

For a correctly associated, locally static patch, linearize a warped
brightness residual in a small 2D pixel displacement:
`r ≈ G δu + ε`, where the rows of `G` are the prediction-side
gradients `[∂I/∂u, ∂I/∂v]`. The sign depends on residual ordering
and cancels in the information. With known, fixed SPD residual
covariance `Σr`, whitening gives `Iu = Gᵀ Σr⁻¹ G`. This is the
Gauss–Newton information and, for zero-mean Gaussian residuals with
parameter-independent covariance, the local Fisher information.
Shot noise, read noise, quantization, warping, and common exposure
can change or correlate residual errors. If brightness parameters are
estimated, include their Jacobians and eliminate them as nuisance
parameters. T102 fixes brightness parameters within each patch evaluation
and assumes independent residuals with variance `2(.01)²` in normalized
code units for numerical comparison.

Gradient energy sums squared gradients and therefore tracks only the
trace for isotropic residual noise. The full structure tensor carries
directionality. A single edge gives rank one and admits displacement
along the edge. A flat patch gives rank zero. A locally quadratic,
full-rank, correctly specified fit near the correct mode admits inverse
information as a conditional covariance in px². Rank-deficient cases
only constrain an observable subspace. The null directions have no
finite covariance from this model. Repeated patterns, occlusion, or a
wrong correspondence may give a sharp local minimum even when the
match is wrong. Local covariance cannot supply its correctness probability.

In T100 working-domain code, `x' = Tx + (1−T)a`, with fixed modeled
path signal `a`. Its gradient includes both `T ∇x` and
`(x−a) ∇T`. With spatially constant transmission and fixed noise,
information scales by `T²`; variable depth, the RGB-E1 transfer,
quantization and clipping break that simple relation. T102 evaluates
the image operator per patch pixel before differentiating. Its forecast
inversion estimates the clear issue patch under sampled issue
transmission and propagates that patch with issue-time stereo geometry.

## Pose propagation

For a positive-depth camera point `X=(x,y,z)` in the rectified left
optical frame, projection is `π(X)=K₂ [x/z,y/z]ᵀ+c` and
`Dπ=K₂ [[1,0,−x/z],[0,1,−y/z]]/z`. Source-camera
back-projection is `Xₛ=zₛK⁻¹[u,v,1]ᵀ`; general destination geometry
uses `X=R Xₛ+t`. A left perturbation in destination coordinates gives
`δX=δt+δθ×X`, with translation in meters and rotation in radians.
For `q=(δt/L,δθ)`, `L=10 m` fixed to the T90 reference path,
`Jq = Dπ [L I, −[X]×]`. Before normalization the Jacobian columns
are px/m and px/rad. The common normalized coordinate measures
translation fractions of 10 m and rotations in radians. Eigenvalues
and weakest modes depend on this scale. Translational sensitivity
decays with depth at fixed bearing. Rotational sensitivity depends
on bearing; the off-diagonal blocks encode their coupling.

With fixed known landmarks and conditionally independent patches, the
sum `Iq = Σᵢ Jq,iᵀ Iu,i Jq,i` is PSD. A row stack whitened with the joint
covariance is needed when residuals are correlated. An uncertain stereo
point with covariance `ΣX` adds approximately
`Dπ R ΣX Rᵀ Dπᵀ` to independent reprojection covariance when both
are defined in the same measurement model. Shared map/measurement
errors need cross terms or joint nuisance elimination. T102 conditions
on depth to isolate the information metric and uses the realized
future patch only in evaluation. The per-sample rank, spectrum,
weakest eigenspace projector and translation/rotation coupling
are recorded. If rotation may vary, effective translational
information is `Itt−Itr Irr⁻¹ Irt` when the rotation block is identifiable.
The reciprocal construction treats translation as nuisance for rotation.
A fixed nuisance block gives the original diagonal information block.
The implementation abstains from a Schur result when its eliminated
block is rank deficient.

Expected information averages pose matrices over admissible atmospheric
draws. Spread in their weakest eigenvalue describes forecast uncertainty.
Even when every matrix is SPD, `E[I⁻¹]` generally differs from
`E[I]⁻¹`; the former can diverge near singularity. The test fixture
gives 0.625 versus 0.4 in one direction. A realized correspondence
covariance would additionally need a qualified detector, associations,
noise, visibility and timing. Forecast ensembles do not supply that calibration.
