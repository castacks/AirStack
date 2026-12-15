# T82 | Parameter identifiability and nonlinear forecast sensitivity

**Disposition B.** The frozen one-issue M07 geometry contains no
stationary temporal-rate information. A timed single 10 m latent ray is
locally full-rank in the restricted model but has a weak λ₀–β direction.
Under the declared low-noise correlated design, adding a centered
24 m ray reduces the scaled β standard-error bound from 1.881 to .583.
The original-spectrum nonlinear forecast shows early burden-mean
sensitivity to β. Variance and quantile contrasts in that temporal
comparison remain within quadrature-prefix discrepancies.

- [Frozen protocol](PROTOCOL.md)
- [Identifiability derivation](IDENTIFIABILITY_DERIVATION.md)
- [Geometry and observation requirements](OBSERVATION_REQUIREMENTS.md)
- [Parameter uncertainty and evidence](PARAMETER_UNCERTAINTY.md)
- [Nonlinear forecast sensitivity](FORECAST_SENSITIVITY.md)
- [Numerical receipt](results.json)

![Local β uncertainty bound for each geometry and observation-noise condition](geometry.png)

The analysis uses population covariances and deterministic quadrature of
the T81 fixture. It runs without additional simulated histories or data.
The limits concern a longitudinal periodic model, four retained positive
harmonics, known mean advection, constrained spectral redistribution and
declared observation noise. The smallest subsequent scientific task is a
desk audit of existing RGB–thermal/M12 records for independently
time-resolved, spectrally distinct support and characterized cross-path
noise. This task proposes measurement requirements without starting a
campaign or making a sensor capability claim.

With Python 3.12 and NumPy 2.3.5, run from this directory:

```bash
OPENBLAS_NUM_THREADS=1 python3 -B analysis.py > /tmp/t82-results.json
OPENBLAS_NUM_THREADS=1 python3 -B -m unittest discover
MPLBACKEND=Agg python3 -B plot_results.py
```

Matplotlib 3.10.8 generated the figures. Seven T82 checks, five T81 checks,
eight T80 regressions and 13 T79 regressions passed on CPU.
