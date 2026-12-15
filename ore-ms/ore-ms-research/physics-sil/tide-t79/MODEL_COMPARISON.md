# Bounded relaxation model comparison

Hold the retained modes, spectral powers, mean-flow phase, and deterministic mean fixed throughout a temporal comparison. The DC policy is chosen separately and held fixed across candidates. Use R0 as the frozen M05 reference when the matching basis and spectrum are used. A constant-rate control on an expanded spectrum shares R0 dynamics and differs in spatial support from frozen M05. T74's S and ST already shared an expanded spectrum, which separates their temporal comparison from that spatial change. [M05 reference](../../m05/SCIENTIFIC_MODEL.md) · [T74 comparison](../tide-t74/README.md)

| Candidate | Co-moving correlation of a resolved nonzero mode | Assumption and comparison role |
| --- | --- | --- |
| R0 | $e^{-\lambda_0 \lvert s\rvert}$ | Uniform Markov relaxation. Reference and nested control for a scale-dependent effect. |
| R1 | $e^{-(\lambda_0+C_m\epsilon^{1/3}\lVert k\rVert^{2/3})\lvert s\rvert}$ | One additional effective mixing coefficient. Turnover scaling motivates the dependence on $k$ but does not fix the autocorrelation shape. |
| R2 | $e^{-(\lambda_0+C_m\epsilon^{1/3}\lVert k\rVert^{2/3}+\kappa \lVert k\rVert^2)\lvert s\rvert}$ | Retains the exact molecular sink in the drift. Use independently known $\kappa$ in common simulation or physical units. If R1's rate was already fitted to total decay, refit the mixing part on development evidence before comparing R2. |
| RS | $e^{-\tfrac12(U_s\lVert k\rVerts)^2}$ | Eulerian random sweeping of a frozen small-scale pattern by a shared random velocity, after removing mean-flow phase. A Gaussian covariance comparator. |
| T74 S / ST | One common or two empirical band constants | Same spectrum and fitted signed phase within T74. Useful discrepancy comparator on that longitudinal projection. |

Under inertial-range phenomenology a scale $\ell$ has characteristic velocity difference proportional to $(\epsilon \ell)^{1/3}$. The inverse turnover time $\delta u_\ell/\ell$ then scales as $\epsilon^{1/3}\lVert k\rVert^{2/3}$, with the convention for $\ell$ absorbed by $C_m$. This motivates R1 for separated inertial scales and approximately homogeneous, stationary conditions. It supplies no derivation of a passive-scalar Eulerian exponential covariance. At energy-containing scales, finite-box effects and forcing matter. At small enough scales the diffusion rate grows more rapidly than the mixing term, and the isolated inertial argument ceases to be valid. The crossover from equality of those terms would be $k_*=(C_m\epsilon^{1/3}/\kappa)^{3/4}$ for positive coefficients, which is useful only inside a resolved, applicable range. T73–T74 do not establish that such a range exists for their projected bands. [Kolmogorov's similarity argument](https://doi.org/10.1098/rspa.1991.0075)

For RS let the common sweep $V$ be Gaussian with covariance $\Sigma_s$, time-constant over the idealized decorrelation window and independent of initial mode amplitudes. Conditional on the sweep, a frozen pattern evolves by the phase $e^{-ik\cdot (U+V)t}$. The characteristic function yields

$$
R_k(s)=e^{-ik\cdot U s}\exp[-s^2 k^\top\Sigma_s k/2].
$$

For isotropic $\Sigma_s=U_s^2 I$, $U_s$ denotes the standard deviation of one velocity component. The frequency spread is $U_s\lVert k\rVert$ and the e-fold lag is $\sqrt{2}/(U_s\lVert k\rVert)$. For each mode this kernel is PSD because it is a Gaussian-weighted mixture of pure phase covariances. For unequal times the common-sweep mixture can be non-Gaussian and share higher-order dependence across modes, even when cross-mode second moments vanish. A Gaussian process using the same covariance is a second-order surrogate. Since $\rho(2s)=\rho(s)^4$ for Gaussian sweeping at $s>0$ with nonzero width, while exponential OU has $\rho(2s)=\rho(s)^2$, a scalar OU transition cannot represent RS exactly. The distinction is also visible at very short lags, with a smooth quadratic loss under idealized sweeping and a linear cusp under OU. No exponential approximation to RS is used. [Wilczek and Narita, equations 1–6](https://doi.org/10.1103/PhysRevE.86.066308)

## Compact parameter reference

| Quantity | Dimensions | Treatment |
| --- | --- | --- |
| $k,U,s,\omega$ | $L^{-1},L/T,T,T^{-1}$ | Angular wave number from domain geometry. Mean drift preferably constrained from velocity or phase. |
| $\epsilon$ | $L^2/T^3$ | Kinetic dissipation per unit mass. Calibrate independently in the candidate's unit system if possible. |
| $C_m,\gamma=C_m\epsilon^{1/3}$ | $1,L^{2/3}/T$ | Only the combined mixing coefficient $\gamma$ enters a single stationary decay law. |
| $\kappa,\lambda_0,\lambda_{\rm dc}$ | $L^2/T,T^{-1},T^{-1}$ | $\kappa$ is known in a qualified simulation. The intercept and zero-mode policy require distinct constraints. |
| $U_s$ | $L/T$ | Sweep scale. Only $|U_s|$ appears in the isotropic covariance. |
| $A_k,P_k,b_k$ | $[\theta],[\theta]^2,[\theta]/\sqrt T$ | $P_k$ is fixed for like-for-like comparisons. OU amplitude is set by $P_k$ and $\lambda_k$. |
| $h,B_h,H_k$ | $L,[\theta]L,L$ | Ray length, signed integral and its harmonic response. Point response is dimensionless. |

A single-domain longitudinal slice can mix multiple transverse wavevectors at the same axial harmonic. Consequently the effective axial order may not be the $\lVert k\rVert$ in a physical mixing or diffusivity law. Also, the box discretizes scales, repeats correlations at periodic displacements, and says nothing about transport across open atmospheric boundaries. [Identifiability and evidence](IDENTIFIABILITY_AND_LIMITATIONS.md)
