# Spectral and conditional sensitivities

For a ray of length $h$ centered at $c$, the longitudinal forward average
response is $H_n(h,c)=e^{ik_nc}\operatorname{sinc}(k_nh/2)$ with
$\operatorname{sinc}(z)=\sin(z)/z$. A reverse ray with the same endpoints
has the same average. The integral multiplies the response by $h$. A
point has $H_n(0,c)=e^{ik_nc}$. At DC the average and point response
are one and the integral response is $h$. A negative sinc retains its
sign in the cross-response even though it disappears from auto power.

Set $s=t-t'$, $z_n=|k_n|^{2/3}$, $P_n=P_n^{(0)}+\alpha\Delta P_n$,
and $G_n=2\operatorname{Re}[H_n\overline{H'_n}e^{-ik_nUs}]$.
The mode-resolved complex covariance is
$P_n\exp[-(\lambda_0+\beta z_n)|s|-ik_nUs]$.
Use its positive-mode contribution with conjugate multiplicity two in the
real field. The point–point, ray–ray and point–ray covariance all have
the same form with their respective responses:

$$
K=P_0H_0H_0'e^{-\lambda_0|s|}
    +\sum_{n>0}P_n G_n e^{-(\lambda_0+\beta z_n)|s|}.
$$

For fixed geometry, mean and drift, $\partial_{\lambda_0}K=-|s|K$,
$\partial_\beta K=-|s|\sum z_n P_n G_n e^{-\lambda_n|s|}$, and
$\partial_\alpha K=\sum\Delta P_n G_n e^{-\lambda_n|s|}$.
The same derivatives apply to the complex mode covariance by substituting
the complex phase in place of the real projection. DC has no $\beta$
or $\alpha$ derivative. At zero lag both rate derivatives vanish. Since
$\sum\Delta P_n=0$, stationary point variance is invariant, while ray
variance can change through harmonic attenuation.

Known advection allows phase-aligned modal correlation to give
$-\log|\rho_n(s)|/|s|=\lambda_0+\beta z_n$ at nonzero lag. Two powered
modes with distinct $z_n$ give rank two, including a supported DC plus a
nonzero mode. One powered scale has a rank-one rate sensitivity.
A narrow range of $z_n$ or lag support weakens the separation. A single
aggregated covariance at one lag supplies one scalar, and a single
stationary spatial snapshot supplies neither rate. Multiple lags may
resolve the aggregated parametric mixture locally. The design tests
local rank, with no global identifiability claim.

For noisy observation covariance $S=K_{YY}+R$, cross block $B=K_{*Y}$,
and target block $D=K_{**}$, put $G=BS^{-1}$. Then
$dG=(dB-G\,dS)S^{-1}$,
$d\mu_*=(dG)(y-\mu_Y)$, and $dV_*=dD-(dG)B^\top-G(dB)^\top$
for fixed means. The receipt gives 4 s linear derivatives at the
declared local case. For the single 10 m average, changes on the
parameter scales $(1/6,0.4,1)$ give mean derivatives
$(-.0866,-.0315,-.0118)$ and variance derivatives $(.1150,.0419,-.1276)$.
The illustrative residual is 0.4 per issue channel. The forecast target
excludes future measurement noise.

For centered Gaussian observations the per-block Fisher matrix is
$I_{ij}=\frac12\operatorname{tr}(S^{-1}S_iS^{-1}S_j)$.
The implementation takes singular values of vectorized Cholesky-whitened
derivatives on declared parameter scales. Rank is the rank of that matrix,
and the Fisher condition number is the squared singular-value ratio.
Inverse information over 64 independent blocks gives a local standard
error bound and inferred parameter correlation under the model.

Frozen M07 admits four detector codes in the checked matched issue, all
responding to the same nonlinear path-average burden through the declared
nuisance case. The local Jacobian from the latent state to these codes
factors through one burden derivative, hence has rank at most one. The
fixed-noise ideal response gives about 576 units of scalar burden
information at burden 0.5. Stationary one-issue likelihood information
for both rates is zero because their changes leave the full issue-state
law invariant. Multimodality can improve burden inference without adding
independent spatial filters. M07 likelihood curvature in burden and
Gaussian linear latent Fisher information describe different operators.
