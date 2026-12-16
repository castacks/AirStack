# Joint state–parameter forecast

Let $\theta=(\lambda_0,\beta,\alpha)$ with $\lambda_0>0$, $\beta\ge0$ and
$0\le\alpha\le1$. T82's bounded interpolation prescribes
$P_n(\alpha)=P_n^{(0)}+\alpha\Delta P_n$ for each positive mode. Keep
$P_0=0.2$, $P_0+2\sum_{n>0}P_n=1$, and zero deterministic latent mean.
The real DC relaxes at $\lambda_0$, and each positive mode relaxes at
$\lambda_n=\lambda_0+\beta|k_n|^{2/3}$ with phase $k_nU$.
The fixed-frame complex transition multiplier is
$a_n(\Delta)=e^{-(\lambda_n+ik_nU)\Delta}$. The proper complex innovation
variance is $P_n(1-|a_n|^2)$, split evenly across real quadratures.
The centered state in real coordinates has a stationary Gaussian prior
conditional on $\alpha$. Given one fixed $\theta$, exact Gaussian transitions
with independent innovations compose across all horizons in a path.

For stationary initialization and issue evidence $y$, write
$p(\theta,x_0)=\pi(\theta) p_\alpha(x_0)$.
Frozen M05 logistic and M08 midpoint averaging give dimensionless
burden $b(x)$. The admitted M07 detector likelihood $L(y\mid b(x_0))$
with the frozen M08 grid interpolation enters once. Define
$Z_\alpha(y)=\int L(y\mid b(x))p_\alpha(x)\,dx$. Then

$$
\begin{aligned}
p(\theta,x_0\mid y)&\propto \pi(\theta)p_\alpha(x_0)L(y\mid b(x_0)),\\
p(\theta\mid y)&\propto \pi(\theta)Z_\alpha(y),\\
p(\lambda_0,\beta\mid\alpha,y)&=\pi(\lambda_0,\beta\mid\alpha).
\end{aligned}
$$

The last equality follows from stationary initialization and the
single-issue likelihood. Rate marginals can move through prior dependence
on $\alpha$. For quadrature node $i$ and state draw $j$ the joint weight is
$w_{ij}\propto\pi_i L_{ij}/N_i$. Parameter masses are $\sum_j w_{ij}$ and
within-node state weights follow from conditioning the same array. Independent
recombination of the marginal state and parameter laws would break this
posterior dependence.

For ordered horizons $h_0=0, h_1,\ldots,h_m$, the conditional trajectory
kernel is $\prod_{k=1}^{m} p_\theta(x_k\mid x_{k-1},h_k-h_{k-1})$.
Integrating this kernel against the joint issue posterior and pushing
forward through $b(x_k)$ gives the joint forecast. A single parameter
node applies to every horizon in a trajectory. The frozen policy
compresses each marginal separately for serialization. Cross-horizon
moments use the coherent trajectories before compression.

For the burden vector $B$, let $m_i=E(B\mid\theta_i,y)$, $V_i$ be the
within-node predictive covariance, and $q_i=p(\theta_i\mid y)$. Then

$$
m=\sum_i q_i m_i,\qquad
V=\sum_i q_i V_i+\sum_i q_i(m_i-m)(m_i-m)^\top .
$$

The within term includes residual issue-state uncertainty and future
process innovations. The between term measures changes in conditional
means with parameters. The entire within term can also change with
parameters. The pooled CDF $F_h(z)=\sum_{ij}w_{ij}\mathbf1(B_{ijh}\le z)$
gives the mixture quantile by generalized inversion. Conditional
quantiles are recorded separately from pooled quantiles.

Temporal evidence would enter through a joint likelihood
$\int p_\alpha(x_0)\prod_k p_\theta(x_k\mid x_{k-1})\,
p(y_{0:m}\mid x_{0:m})\,dx_{0:m}$, with conditional products for
independent measurement errors and a joint observation law for correlated
errors. For Gaussian linear projections, the T82 block covariance plus
error covariance gives this likelihood directly. The nonlinear frozen
optics and detector likelihood require numerical integration. Absolute
time and geometry, sufficient independent histories and calibrated shared
errors are needed to interpret temporal rate information.
