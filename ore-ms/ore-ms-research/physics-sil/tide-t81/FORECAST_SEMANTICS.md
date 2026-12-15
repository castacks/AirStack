# Forecast semantics

Each horizon is elapsed time from the current observation in seconds. The
latent state is instantaneous and centered, with coordinates in metres.
Propagation rotates the state once and midpoint positions stay fixed. The
reference rotates the basis at absolute issue-relative time as it propagates
co-moving coefficients. These conventions give the same signed point field.

The M08 target is the average of the 16 logistic-transformed midpoint values
along the declared 10 m path. The frozen targets apply Beer–Lambert
transmission at 550 nm and 11 µm to that effective burden using the declared
band coefficients. All three targets are dimensionless. M07 inference uses
a nonlinear radiance and detector likelihood with nuisance metadata and
channel eligibility. M07's grid posterior determines the information status.
M08 uses the likelihood curve to reweight its own trajectory prior, with the
frozen ESS and fallback rules. Issue noise enters via likelihood. Forecast
spread includes latent state uncertainty and process innovations. Future
detector noise is outside the target.

The T80 Gaussian machinery gives exact joint means and covariances for
signed point and ray projections of a Gaussian prior or linear Gaussian
posterior. An independent frozen-basis quadrature verified the C00 signed
ray covariance. In the checked example, the nonlinear midpoint burden was
0.771672 and applying the logistic to the mean of the same latent midpoint
values gave 0.772658. Applying it to the exact signed Gaussian ray average
gave 0.772569 for that state. The T81 forecast retains the nonlinear
transform at each midpoint and the nonlinear issue likelihood. Weighted
trajectory propagation supplies the uncertainty through both operations.
A signed Gaussian ray integral is a latent quantity in scalar-metres.
Physical extinction additionally requires calibrated nonnegative optical
coefficients and path integration.

M08's serialized burden samples represent individual marginal distributions.
An index in one horizon's sorted samples carries no path identity at another
horizon. Joint covariance comparisons use coherent uncompressed trajectories.
Known invalid range/material, unsupported domain or unsupported dynamics
trigger abstention. Missing or rejected measurements can yield a flagged prior
fallback on a known path. A thermal guard removes the LWIR input before
likelihood evaluation. These are synthetic atmospheric path predictions
under frozen nuisance assumptions. Physical sensor calibration and future
scene visibility are outside the verified scope.
