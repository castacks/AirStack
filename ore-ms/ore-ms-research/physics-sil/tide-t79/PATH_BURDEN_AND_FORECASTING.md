# Path-integrated latent burden and conditional forecasts

## Fourier observation operator

For a fixed straight ray $a=(x_a,\hat n_a,h_a)$ at time $t_a$, $h_a\ge0$, set

$$
B_a=\int_0^{h_a}\theta(x_a+r\hat n_a,t_a)\,dr,\quad
s_a(k)=k\cdot\hat n_a,\quad
H_a(k)=e^{ik\cdot x_a}h_a e^{is_a h_a/2}\operatorname{sinc}(s_a h_a/2),
$$

where $\operatorname{sinc}(z)=\sin(z)/z$, continuously extended at zero. For $s_a\ne0$ this follows from $(e^{is_a h_a}-1)/(i s_a)$. At zero projection the weight is exactly $h_a e^{ik\cdot x_a}$, including for nonzero transverse modes. Code uses NumPy's normalized sinc with argument $s_a h_a/(2\pi)$. A point has $H_a(k)=e^{ik\cdot x_a}$ and $H_a(0)=1$. A path average divides all integral responses by $h_a>0$, including $H_a(0)=h_a$. A zero-length integral is zero, and the short-length average approaches a point evaluation.

With deterministic field mean $m(x,t)$ and centered Fourier state, the mean integral is $\int_0^{h_a}m(x_a+r\hat n_a,t_a)\,dr$, or $h_a m$ for a spatially uniform mean. A prescribed gradient term, if included in the observable rather than subtracted, contributes $h_a\,G\cdot x_a+\frac12h_a^2 G\cdot\hat n_a$ plus the uniform background integral. It is deterministic in this construction. Let $D_k(s)=e^{-\lambda_k\lvert s\rvert}$ for OU or $e^{-s^2k^\top\Sigma_s k/2}$ for RS. All centered linear observation covariances follow from

$$
\operatorname{Cov}(B_a,B_b)
=H_a(0)H_b(0)P_0 e^{-\lambda_{\rm dc}\lvert s\rvert}
 +2\operatorname{Re}\sum_{k\in\mathcal K_+} P_k H_a(k)\overline{H_b(k)}
                         e^{-ik\cdot U s}D_k(s),\qquad s=t_a-t_b .
$$

- Same-time, distinct rays give cross-covariance, including translations, different orientations, and different lengths. For point-to-path covariance replace one $H$ with its point response.
- For the same geometry at unequal times the summand uses $|H_a(k)|^2\cos(k\cdot U s)D_k(s)$. A ray translated with $U$ cancels the known mean-flow phase between times. Moving or differently oriented rays use their actual geometry at both times.
- The single-ray variance is $h_a^2P_0+2h_a^2\sum_k P_k\operatorname{sinc}^2(s_a h_a/2)$. Both path means and covariances scale according to their individual integration or averaging operators.

For a short ray, $\operatorname{Var}(B_h)/h^2$ tends to point variance. In the finite periodic expansion, terms with $s_a\ne0$ have bounded integral amplitudes for each fixed mode. DC and perpendicular modes can contribute variance growing as $h^2$. In one dimension an exact integer number of box periods cancels the nonzero harmonics. Ray lengths can cross spectral zeros and uncertainty need not vary monotonically. In a separate unbounded homogeneous model with integrable along-ray covariance $C_\parallel$, $\operatorname{Var}(B_h)=2\int_0^h (h-r)C_\parallel(r)dr$ and $\operatorname{Var}(B_h)/h\to 2\int_0^\infty C_\parallel(r)dr$. A positive limiting coefficient gives approximately linear integral-variance growth and inverse-length average variance. The periodic model generally does not meet that hypothesis.

## Linear Gaussian conditioning

Let $Y$ be noisy current and historical point or ray observations and $B_*$ the future signed integral vector. Suppose the latent field has a Gaussian law and $Y$ is linear with independent-of-state zero-mean Gaussian noise of covariance $R$. Let $K_{YY}$ be the noiseless observation block, and build $K_{*Y}$, $K_{**}$ from the same operators, allowing different future horizons. With $S=K_{YY}+R$, the predictive distribution is

$$
B_*\mid Y=y\ \sim\ \mathcal N\!\left(
 m_*+K_{*Y}S^{-1}(y-m_Y),\
 K_{**}-K_{*Y}S^{-1}K_{Y*}
\right).
$$

The fixture computes this via Cholesky solves. Singular innovation covariance requires removal of redundant noiseless rows or conditioning on their supported subspace with a consistency check. Observation errors affect inference through $R$. Add future sensor noise separately only for a noisy-observation target. For OU and a posterior on the current real Fourier state, the equivalent state-space prediction is $m_\Delta=F_\Delta m$ for centered state and $P_\Delta=F_\Delta P F_\Delta^\top+Q_\Delta$. Multiply through by the future ray rows. Covariance between states at $t\ge s$ after issue and without further measurements is $F_{t-s}P_s$. Independent per-horizon draws would discard that joint uncertainty. The RS Gaussian-process surrogate can use the block conditioning formula, without replacing its history by a scalar Markov state.

A single issue path average usually loses forecast-relevant state. In a linear model it is sufficient for predicting a future ray from an exactly known current state only if the propagated target row is in the span of the issue row (on the supported state directions). Multiple nonzero rates, displacement, different geometry and the nonlinear observation map can break sufficiency. Conversely, a uniform decay with phase-compensated matching geometry is a useful special case for a single linear target. The fixture checks both exact conditioning and a two-mode equal-issue, unequal-forecast counterexample. [Frozen M08 state-sufficiency study](../../m08/STATE_SUFFICIENCY.md)

## Physical observation and computational boundaries

The scalar here is a **signed latent** with an integral in scalar-units times length. Frozen M05 maps latent burden through a logistic transform into a bounded nonnegative field, then uses band-specific coefficients with units of inverse metres. Its optical depth integrates extinction, and direct transmission is the exponential of negative optical depth. A path average of the transformed field generally differs from transforming the latent path average. The Gaussian distribution and spectral covariance formulas apply to the signed latent and other linear projections. They cease to give the distribution of integrated logistic burden or the likelihood of nonlinear RGB/LWIR observations. For Gaussian latent marginals, one-point transformed means can use Gauss–Hermite quadrature and pairwise transformed covariances use bivariate Gaussian integration followed by spatial quadrature. Full distributions of sums and nonlinear transmission generally require coefficient-space quadrature, moment approximations or predictive sampling. With nonlinear observation conditioning, even the latent posterior need not be Gaussian. Physical geometry, calibration, extinction mapping and band-dependent transport must be supplied separately. No DNS solver-unit path length is converted to metres here. [M05 physical map](../../m05/SCIENTIFIC_MODEL.md) · [M07 likelihood](../../m07/SCIENTIFIC_MODEL.md)

- **M05.** An R1 spectral state would retain exact propagation and phase while admitting a scale-dependent correlation with a prescribed spectrum. This is a candidate latent law with separately specified mean, marginal and regime structure.
- **M07.** For genuinely linear measurements with calibrated errors, the same ray operator supplies a likelihood and posterior. Existing M07 instead infers a single bounded path-average burden from nonlinear radiance/code responses under nuisance and channel-admission constraints. A linearization is a local approximation that requires separate verification and cannot add rank where the geometry and likelihood have none.
- **M08.** The frozen predictor already uses exact OU coefficient updates in a bank of 2,048 prior paths, reweights via issue evidence, then uses nonlinear 16-midpoint path averages and optical transforms. Analytic propagation saves sampling of linear Gaussian projections, not the physics of that optical output. With $d$ real coefficients the transition and diagonal innovation are linear in $d$ for means and diagonal priors. Exact propagation of a dense posterior covariance and a single ray variance can be quadratic in $d$. Conditioning on $m$ readings uses an $m$-dimensional innovation factorization, and large observation banks or mode grids can erode the cost advantage. For small states and linear targets, deterministic moment/quantile calculation removes Monte Carlo error and maintains state, cross-horizon and process covariance. For nonlinear posteriors, conditional Gaussian propagation inside each retained latent draw can integrate linear uncertainty exactly without collapsing a mixture. Nonlinear optical predictions may still need ensemble or quadrature treatment. A matched-accuracy cost comparison was not performed. [M08 scientific model](../../m08/SCIENTIFIC_MODEL.md) · [Frozen ensemble implementation](../../m08/predict.py)
- **RGB–thermal perception.** A future calibrated perception system could consume correlated, band-specific forecast uncertainty. The latent formulas establish neither physical transfer nor calibrated perception decisions.
