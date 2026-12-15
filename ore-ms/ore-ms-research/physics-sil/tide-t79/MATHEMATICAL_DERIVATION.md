# Passive scalar and spectral stochastic dynamics

## Exact dynamics

Let the total scalar be $\Theta=\bar\Theta(t)+G\cdot x+\theta(x,t)$. The gradient $G$ is imposed, uniform and time-independent. Use a periodic box for the fluctuation, constant diffusivity $\kappa$, and a solenoidal velocity $U+u$ with uniform prescribed mean $U$ and $\langle u\rangle=0$. Subtract the uniform mean-flow contribution $U\cdot G$ with the mean equation. For a zero-mean fluctuation source $f$,

$$
\partial_t\theta+U\cdot\nabla\theta+u\cdot\nabla\theta
=\kappa\Delta\theta-u\cdot G+f.
$$

The total $\Theta$ need not be periodic when $G\ne0$. With $A_k=|\Omega|^{-1}\int_\Omega\theta(x)e^{-ik\cdot x}dx$ and $k_i=2\pi n_i/L_i$, use $\theta=\sum_k A_ke^{ik\cdot x}$ and the same convention for $u$. Then

$$
\dot A_k=-(\kappa \lVert k\rVert^2+i k\cdot U)A_k+M_k-G\cdot\widehat u_k+\widehat f_k,\qquad
M_k=-i\sum_p[(k-p)\cdot\widehat u_p]A_{k-p}.
$$

Incompressibility gives $p\cdot\widehat u_p=0$, so the dot product can use $k$. Mean transport contributes phase alone. Turbulent transport is a velocity–scalar convolution. Molecular diffusion is a known diagonal sink, and the mean-gradient term is explicit production through the velocity mode. For half-variance $E_k=|A_k|^2/2$,

$$
\dot E_k = \operatorname{Re}(\overline A_k M_k)
 -\kappa \lVert k\rVert^2|A_k|^2
 -\operatorname{Re}(\overline A_k\,G\cdot\widehat u_k)
 +\operatorname{Re}(\overline A_k\widehat f_k).
$$

The sum of the first term is $-\langle u\cdot\nabla(\theta^2/2)\rangle=0$ on the periodic domain. It redistributes variance, so resolved truncations can exchange variance with omitted modes. The summed diffusion sink is $-\kappa\langle|\nabla\theta|^2\rangle$. Gradient production sums to $-G\cdot\langle u\theta\rangle$, whose sign depends on the scalar flux. These are exact identities. An effective model needs a closure for the unknown convolution, unresolved transfers and production statistics. Solving the molecular term exactly does not determine those statistics. [Frozen T75 numerical contract](../tide-t75/PROTOCOL.md)

## Proposed diagonal OU closure

On a retained half-set, write the centered modes as independent, proper complex Gaussian processes within a stationary regime,

$$
dA_k=-(\lambda_k+i\omega_k)A_k\,dt+b_k\,dW_k,\qquad
\omega_k=k\cdot U,\qquad W_k=(B_{k,1}+i B_{k,2})/\sqrt2 .
$$

Here the real Brownian motions are independent with variance increment $dt$, so $\mathbb E[dW_k\,d\overline W_k]=dt$ and $\mathbb E[dW_k^2]=0$. The model assumes memoryless linear relaxation and additive innovations diagonal in the retained basis. It is a closure for effective temporal statistics, generally including unresolved forcing and production. Independent Gaussian innovations do not follow from the exact convolution. Diagonal covariance follows at second order from spatial homogeneity, and independence follows within the Gaussian model. The closure does not enforce inviscid variance conservation or reproduce inter-band flux, correlated energy surges or intermittency pathwise.

For step $\Delta\ge0$, the integrating factor yields

$$
a_k(\Delta)=e^{-(\lambda_k+i\omega_k)\Delta},\qquad
A_k(t+\Delta)\mid A_k(t)\sim\mathcal{CN}(a_k A_k(t),Q_k(\Delta)),
$$

$$
Q_k(\Delta)=|b_k|^2\int_0^\Delta e^{-2\lambda_k r}\,dr
=\frac{|b_k|^2}{2\lambda_k}(1-e^{-2\lambda_k\Delta}).
$$

The complex variance here is $\mathbb E|A-\mathbb E A|^2$, twice each quadrature variance. A prescribed stationary power $P_k=\mathbb E|A_k|^2$ requires $b_k=\sqrt{2\lambda_k P_k}$ up to an irrelevant complex phase. Then $Q_k=P_k(1-|a_k|^2)$, which preserves $P_k$ exactly and combines correctly over unequal time steps. For a Gaussian initial variance $V_k(t)$, the predicted variance is $|a_k|^2 V_k(t)+Q_k$. For a full covariance the corresponding update is $F V F^*+Q$ with diagonal $F$ and $Q$ in mode coordinates. The condition $\lambda_k>0$ gives a unique invariant mode law at fixed coefficients. At $\lambda_k=0$, the integral gives $Q_k=|b_k|^2\Delta$, so finite stationary power requires $b_k=0$. Such a mode preserves an initialized law under phase rotation without mixing. Negative rates are excluded. [Särkkä and Solin, Chapter 6](https://users.aalto.fi/~asolin/sde-book/sde-book.pdf#page=85)

For signed lag $s=t-t'$,

$$
\mathbb E[A_k(t)\overline{A_j(t')}]
=\delta_{kj}P_k e^{-\lambda_k \lvert s\rvert-i\omega_k s}.
$$

Set $A_{-k}=\overline A_k$, even $\lambda,P$, odd $\omega$, and conjugate the innovations across each pair. Use an independent **real** zero mode with centered covariance $P_0e^{-\lambda_{\rm dc}\lvert s\rvert}$. Its real Wiener normalization has variance $dt$. The real field covariance for uniform deterministic mean is

$$
C(x,t;x',t')=P_0e^{-\lambda_{\rm dc}\lvert s\rvert}
  +2\sum_{k\in\mathcal K_+} P_k e^{-\lambda_k\lvert s\rvert}
             \cos\{k\cdot(x-x'-Us)\}.
$$

Nonnegative powers and a valid stationary time covariance per mode make every finite observation covariance PSD by projection of the underlying Gaussian field. Directions of phase and units follow the Fourier sign convention above. A finite retained spectrum guarantees finite point variance. An infinite extension, if considered, would need summable powers for finite point variance.

## Zero mode and the M05 limit

- For an imposed deterministic spatial mean, put the mean into $m(x,t)$ and set $P_0=0$. With source-free periodic fluctuation dynamics the volume mean is conserved. A conserved random offset uses $\lambda_{\rm dc}=0$, $b_0=0$, and an initial real random value with variance $P_0$.
- A forced, nonconserved real zero mode may instead use $\lambda_{\rm dc}>0$, $b_0=\sqrt{2\lambda_{\rm dc}P_0}$. This gives the stochastic zero harmonic used by frozen M05. Setting an unforced physical zero mode to this law changes its conservation assumption.
- At constant $\lambda_k=\lambda_{\rm dc}=1/\tau$, retain M05's $k_n=2\pi n/L$ for $n=1,2$, $P_0=\sigma^2w_0$, and $P_{k_n}=\sigma^2 w_n/2$. The mapping is $A_{k_n}=\sqrt{w_n}(X_{c,n}-iX_{s,n})e^{-ik_nUt}/2$ for independent co-moving real coefficients $X$, each with stationary variance $\sigma^2$. The covariance becomes $\sigma^2e^{-\lvert s\rvert/\tau}[w_0+\sum_{n=1}^2 w_n\cos(k_n(x-x'-Us))]$, with $L=64$ m and $w=(0.2,0.5,0.3)$. For nonzero co-moving coefficient means, propagate deviations around the known transported mean. Across prescribed mean switches, compose the affine updates with continuous state at the switch. A fixed mean spectrum and stationary initialization are needed for the stationary expression. This recovers the frozen M05 latent law. The unchanged logistic and optical mappings are additional operations. [Frozen M05 dynamics and units](../../m05/SCIENTIFIC_MODEL.md)
