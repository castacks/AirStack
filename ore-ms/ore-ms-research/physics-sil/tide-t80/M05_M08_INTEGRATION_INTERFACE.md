# M05–M08 integration interface

- **M05.** The state is centered and ordered as
  `[A0, Re(A1), Im(A1), ...]` in the fixed spatial frame. A frozen M05
  co-moving quadrature pair maps to
  $\sqrt{w_n}(X_c-iX_s)e^{-ik_nUt}/2$. C00 recovers the stationary Gaussian
  law with the original advection sign. Prescribed nonuniform forcing and
  switched means from M05 are outside the stationary candidate interface.
- **M06.** Use `observe` with points to evaluate the signed latent state at
  path quadrature nodes. Apply the existing M05 logistic and temperature
  mappings there, then use the M06 segment transport and detector conventions.
  The logistic path average generally differs from the logistic of the
  latent average. Nonnegative optical extinction and physical RGB–thermal
  measurements require the respective forward models and calibrated inputs.
- **M07.** `operator` returns linear response rows and deterministic offsets.
  `condition` applies to simultaneous linear measurements with Gaussian
  errors. Asynchronous observations can use the stationary kernel and the
  T79 block conditioning formulation. Frozen M07 instead derives a bounded
  burden posterior from nonlinear detector codes and its nuisance and
  admission rules. A nonlinear issue likelihood generally yields a
  non-Gaussian spectral posterior.
- **M08.** `forecast` takes a Gaussian issue-state posterior and ordered
  query tuples of horizon and point/ray geometry. It returns joint latent
  means and covariance, with central marginal intervals available.
  `stationary` and `advance` accept an explicit NumPy Generator.
  To resume a path, persist the centered state, time, model parameters,
  bit-generator type and its `bit_generator.state`, then restore the state
  on the same generator type. An `advance` call without RNG gives the
  conditional mean. Nonlinear forecasts can use node-level Gauss–Hermite
  quadrature for low-order moments or joint ensembles for transformed path
  distributions and sensor targets, preserving shared paths across horizons.

Start with one synthetic adapter fixture that feeds candidate draws through
the frozen M08 midpoint logistic operator and M07 issue likelihood with its
existing guards. In C00, verify agreement with the frozen path marginals
within sampling error under matched issue observations and geometry before
trying R1. Keep the existing frozen implementations as separate references.

The candidate supports one periodic longitudinal coordinate. Ray orientation
is forward or backward along that coordinate. No transverse or 3D transport
capability is inferred. Zero-length integrals are supported and averages
require positive length. Conditioning is on the issue state, with zero
horizon allowed in the joint forecast.
