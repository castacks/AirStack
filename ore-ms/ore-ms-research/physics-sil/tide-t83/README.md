# T83 | Parameter-aware environmental forecasting

**Disposition B.** The parameter-aware extension is implemented and
mathematically verified. Under the two declared illustrative mixtures,
forecast changes did not clear materiality and integration-error
criteria. Fixed-parameter forecasts did not consistently understate
uncertainty on this fixture.

- [Prospective protocol](PROTOCOL.md)
- [Joint state–parameter derivation](PARAMETER_AWARE_FORECAST_DERIVATION.md)
- [Uncertainty decomposition](UNCERTAINTY_DECOMPOSITION.md)
- [Forecast comparison and numerical limits](FORECAST_COMPARISON.md)
- [Machine-readable results](results.json)

The extension reuses the T81 nonlinear burden and frozen M07–M08 policy.
It binds a private weighted bank to the frozen function and supports
joint, RGB-only, LWIR-only, persistence, physics-prior and climatology
policy methods. The fixed sensitivity methods with different nominal
dynamics are outside this interface. Input parameter masses, rate
curves and finite-set envelopes are illustrative, with no defensible
empirical parameter distribution supplied by the current observations.

The candidate implementation phase can close at its present synthetic
verification scope. Reopening empirical model selection would require
qualified, independently timed and noise-characterized observations with
contrasting spatial transfer functions and demonstrated relevance to the
forecast targets. T82's 10 m + 24 m ray pair is one prospective design.
No physical calibration or empirical skill is established.

From this directory, with Python 3.12 and NumPy 2.3.5:

```bash
OPENBLAS_NUM_THREADS=1 python3 -B assess.py > /tmp/t83-results.json
OPENBLAS_NUM_THREADS=1 python3 -B -m unittest discover
MPLBACKEND=Agg python3 -B plot_results.py
```

The receipt includes descriptive run times. Scientific values reproduce
under the recorded integration settings. Matplotlib 3.10.8 rendered the
figure.
