# T81 | Spectral candidate integration and frozen forecast equivalence

**A. C00 baseline integration equivalence established.** C00 reproduced
the frozen stationary M05 latent behavior and M08 forecast pipeline in
matched synthetic tests. C10, C01 and C11 each passed the same interface
smoke test with stationary point variance one. Their mixing coefficient and
extended spectrum remain illustrative.

- [Interface traceability](INTERFACE_TRACEABILITY.md)
- [Equivalence results](EQUIVALENCE_RESULTS.md)
- [Forecast semantics and scope](FORECAST_SEMANTICS.md)
- [Frozen test protocol](protocol.json) and [numerical receipt](verification.json)

The adapter reuses the frozen M08 forecast policy with a private binding for
the candidate trajectory bank. It reuses the M05 logistic and retains M07
channel admission, likelihoods, and M08 weighting, fallback and quantile
compression. Run from this directory with Python 3.12 and NumPy 2.3.5:

```bash
OPENBLAS_NUM_THREADS=1 python3 -B test_equivalence.py --receipt /tmp/t81-verification.json
(cd ../tide-t79 && OPENBLAS_NUM_THREADS=1 python3 -B -m unittest discover)
(cd ../tide-t80 && OPENBLAS_NUM_THREADS=1 python3 -B -m unittest discover)
```

T81 covers the frozen stationary M08 environment case and its forecast
interface on synthetic issues. Physical calibration and empirical forecast
evaluation remain open. The smallest subsequent assessment is a prospective
CPU-only simulation with independently seeded held-out latent histories,
fixed candidate parameters and geometry, and a paired horizon-wise scoring
rule. Include explicit synthetic truth families so any advantage can be
attributed to the assumed data-generating regime.
