# T79 | Spectral stochastic dynamics and path forecasting

**B. Multiple mathematically valid candidates remain empirically indistinguishable.** A diagonal spectral OU model can give scale-dependent relaxation and preserve a prescribed spectrum. It yields exact Gaussian moments for signed latent ray integrals and linear-observation forecasts. **R1** is the smallest candidate worth developing next. It adds one effective mixing coefficient to R0. R2 retains independently known molecular diffusion and RS retains the Gaussian-in-lag signature of random sweeping. The retained T73–T74 evidence motivates their comparison without selecting a physical mechanism.

- [Mathematical derivation](MATHEMATICAL_DERIVATION.md) gives the exact mean advection, turbulent transfer, imposed-gradient production and diffusion terms before introducing the OU closure.
- [Model comparison and parameter reference](MODEL_COMPARISON.md) states the assumptions, dimensional conventions and applicable ranges for R0, R1, R2, RS and the empirical T74 comparator.
- [Path burden and forecasting](PATH_BURDEN_AND_FORECASTING.md) derives exact ray operators, cross-covariances and conditional moments, and relates the linear Gaussian scope to the nonlinear M07–M08 implementation.
- [Identifiability and limitations](IDENTIFIABILITY_AND_LIMITATIONS.md) separates structural identification from the existing evidence and gives the engineering research recommendation.

## Verification

Thirteen deterministic CPU-only tests cover the exact Fourier variance budget, rate units, complex OU transition and stationary variance, the frozen M05 latent limit, Gaussian sweeping, covariance symmetry and PSD, line integration, limiting cases and multi-horizon conditional moments. Direct Fourier transforms, numerical quadrature and a separately assembled real state-space information-form calculation provide the reference calculations. No physical validation follows from these checks.

From this directory with Python 3 and NumPy installed, run the following. The reference run used Python 3.12 and NumPy 2.3.5.

~~~bash
OPENBLAS_NUM_THREADS=1 python3 -m unittest discover -v
~~~

The tests call the frozen M05 latent helpers and read the frozen M08 configuration. They use synthetic states and require no TIDE data or GPU. T78A was accepted and the DNS execution campaign is closed for this research phase. The sealed T78 checkpoint remains a conditional future option. T78 remains inconclusive and both scientific tiers are ineligible. [T78 outcome](../tide-t78/OUTCOME.md) · [T78A review](../tide-t78a/README.md)
