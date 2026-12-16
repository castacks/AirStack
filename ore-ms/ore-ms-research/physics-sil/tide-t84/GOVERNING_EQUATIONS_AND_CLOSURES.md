# Governing equations, closures and forecasts

## Exact transport and spectral budget

In the T79 periodic incompressible setting, decompose the scalar into a
uniform background, an imposed gradient $G$ and a fluctuation $\theta$.
After subtracting mean-gradient advection from the background equation,

$$
\partial_t\theta+U\cdot\nabla\theta+u\cdot\nabla\theta
=\kappa\Delta\theta-u\cdot G+f.
$$

Here $U$ is prescribed uniform velocity, $u$ is solenoidal, $\kappa$ is
molecular diffusivity and $f$ is the fluctuation source. Fourier expansion
with $k_j=2\pi n_j/L_j$ and $A_k=|\Omega|^{-1}\int\theta e^{-ik\cdot x}dx$
gives

$$
\dot A_k=-(\kappa|k|^2+i k\cdot U)A_k
-i\sum_p[(k-p)\cdot\widehat u_p]A_{k-p}
-G\cdot\widehat u_k+\widehat f_k .
$$

Mean advection changes phase. Molecular diffusion removes variance.
The convolution transfers variance among modes and its contribution to
the full periodic variance budget sums to zero under incompressibility.
Gradient production and forcing supply or remove variance according to
their covariances. The exact equation leaves a coupled velocity–scalar
system. [T79 derivation](../tide-t79/MATHEMATICAL_DERIVATION.md)

## Effective spectral closure

The retained model is a finite longitudinal Gaussian law with a prescribed
stationary spectrum, independent proper complex innovations per positive
mode, and conjugate coefficients on negative modes. R1 uses the
physics-motivated approximation
$\lambda_k=\lambda_0+\beta|k|^{2/3}$, $\beta=C_m\epsilon^{1/3}$.
Turnover scaling motivates the exponent over appropriate regimes.
The governing convolution does not resolve the effective coefficient,
the exponential time law or statistical independence. The synthetic real
DC mode relaxes at $\lambda_0$. It represents the forced frozen M05 zero
harmonic. A conserved physical mean is a different assumption.

Given the closure, the exact OU multiplier is
$a_k=e^{-(\lambda_k+ik\cdot U)\Delta}$ and complex innovation variance is
$P_k(1-|a_k|^2)$, where $P_k=E|A_k|^2$ and each real quadrature receives
half. The real zero mode uses $P_0(1-e^{-2\lambda_0\Delta})$. Stationary
power is invariant with rate. Point variance is $P_0+2\sum_{k>0}P_k$.
T80 and T82 preserve that total, the mean and the DC budget across
configurations. [T80 comparison](../tide-t80/MODEL_COMPARISON.md)

## Path operators and conditional prediction

For a uniform longitudinal ray average centered at $c$ with length $h$,
$H_k=e^{ikc}\mathrm{sinc}(kh/2)$, where $\mathrm{sinc}(z)=\sin z/z$.
The integral multiplies by $h$ and the short-ray average tends to a point.
For signed lag $s$, multiply the modal kernel
$P_k e^{-\lambda_k|s|-ikUs}$ by each pair's $H_k\overline{H'_k}$ and sum
with conjugate multiplicity and DC. These are analytical signed latent
covariances. Linear Gaussian conditioning gives a joint forecast over
multiple horizons. [T79 path derivation](../tide-t79/PATH_BURDEN_AND_FORECASTING.md)

The frozen nonlinear pipeline averages the logistic of latent values
at 16 fixed midpoint locations on the 10 m ray. M07 admits detector codes
under a constrained nuisance case, and the frozen likelihood reweights
the issue paths. T81 verified this pipeline with C00 at 0, 2, 6, 18 and
48 s. M08 serializes marginal burden samples, while coherent trajectories
support joint covariance before compression. Band transmission targets
use the frozen synthetic coefficients. [T81 forecast semantics](../tide-t81/FORECAST_SEMANTICS.md)

## Identification and parameter uncertainty

Two phase-resolved powered modes at distinct $|k|^{2/3}$ can separate
the intercept from the mixing coefficient in R1. An aggregated ray
mixes modes, and a stationary single M07 issue leaves the rate law
conditional on the spectrum at its prior. T82 found near-degenerate
aggregated rate combinations despite local full rank in its timed
fixture. T83 keeps one parameter node per trajectory, conditions the
joint state–parameter law on the issue likelihood, and integrates the
resulting nonlinear forecast distribution. Total covariance adds the
posterior mean of within-node covariances to the covariance of node
means. Mixture quantiles come from the pooled CDF.
[T82 derivation](../tide-t82/IDENTIFIABILITY_DERIVATION.md) · [T83 derivation](../tide-t83/PARAMETER_AWARE_FORECAST_DERIVATION.md)
