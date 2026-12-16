# Predictive covariance decomposition

All entries describe dimensionless nonlinear path burden from the fixed
matched T81 issue. Within-node covariance uses the frozen likelihood and
exact spectral transitions through the nonlinear midpoint operator.
Between-node covariance is computed from conditional mean vectors with
posterior parameter probabilities. Both terms are positive semidefinite.
An individual off-diagonal element of either term may be negative.

| Illustrative distribution | Within variance at 2 s | Between variance at 2 s | Between fraction at 2 s | Total covariance, 2 s × 6 s | Between covariance, 2 s × 6 s |
| --- | ---: | ---: | ---: | ---: | ---: |
| Rate only | .0246362 | 3.64e−7 | .00148% | .00782769 | −4.98e−8 |
| Linked spectrum | .0244898 | 2.86e−6 | .0117% | .00773576 | −2.74e−7 |

A positive between term does not imply excess variance over a chosen
fixed-node forecast. The fixed R1 2 s variance is .0246733. Both tested
mixtures have smaller estimates, owing to changes in the average within
term. The largest between variance is about 2.9e−6 under the linked
spectrum. It is small against total conditional spread and the
preregistered materiality criterion. The figure uses separate ordinate
scales to make these contributions legible.

![Within and between parameter variance on separate scales](uncertainty.png)

A single issue leaves the rate-only weights at 1/9 and produces the same
likelihood evidence at every rate node. In the linked case the posterior
node masses span .1042–.1181, and the illustrative posterior means change
from $(.16667,.40000,.50000)$ to $(.16551,.40811,.51043)$. All rates
move only because the illustrative distribution associates them with
spectral power and the issue likelihood can distinguish its implications
for burden. The issue supplies no direct temporal-rate evidence.

For the specified R1 curves, changes in total forecast variance were
smaller than the integration bound. The 2 s finite-set burden means span
.47080–.47291 for the rate-only curve and .47090–.47638 for the linked
curve. An envelope reports the extents of the evaluated parameter set
and carries no probability interpretation. This highlights sensitivity
to the choice of spectrum without resolving an empirical distribution.

T82's 10 m + 24 m pair is a prospective measurement design because it
adds distinct spectral support. Its 64 independent blocks are a model
assumption about effective replication. Consecutive frames from one
trajectory do not constitute those independent blocks. A future design
should assess whether extra support reduces uncertainty in forecast
targets that matter, especially the spectrum and any rate combination
with detectable nonlinear forecast sensitivity. Improving precision
along a weak forecast direction alone can have little practical value.
