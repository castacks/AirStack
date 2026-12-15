# T80 | Controlled R1 spectral candidate

**A. R1 candidate implemented and mathematically verified.** Four longitudinal
Gaussian OU models isolate the relaxation law and the spatial spectrum under
equal stationary point variance, latent mean and DC contribution. The extended
spectrum and mixing coefficient are illustrative synthetic fixtures.

- [Comparison and factorial effects](MODEL_COMPARISON.md)
- [Parameter register](PARAMETER_REGISTER.md)
- [M05–M08 integration interface](M05_M08_INTEGRATION_INTERFACE.md)
- [Machine-readable comparison](verification.json)

The CPU-only implementation uses Python 3.12 and NumPy 2.3.5 in the reference
run. From this directory:

```bash
OPENBLAS_NUM_THREADS=1 python3 -B -m unittest discover -v
OPENBLAS_NUM_THREADS=1 python3 -B ../tide-t79/test_spectral.py
OPENBLAS_NUM_THREADS=1 python3 -B compare.py
```

Eight T80 test cases cover the 16 requested verification areas across shared
fixtures, with 13 T79 regression cases. T80 uses independent Gauss–Legendre
quadrature, a precision-form posterior, the T79 observation-space Gaussian
conditioner, frozen M05 source, and 60,000 seeded trajectories per arm.
Tests use synthetic input and need no GPU or external data.

The next integration task is a CPU fixture adapter with the frozen M07
likelihood and M08 nonlinear targets. The candidate applies to signed
longitudinal latent fields and linear observations. Empirical identification,
physical sensor calibration and operational forecasting remain open.
