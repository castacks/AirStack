# T97 | Clear-scene geometric qualification

**Disposition D.** The nonperiodic fixture recovered independently
correct correspondences, but both modalities passed only six of eight
clear pairs because of signed translation-direction errors. Gate C
remained closed.

- [Frozen protocol](PROTOCOL.md)
- [T96 audit and clear qualification](GEOMETRIC_QUALIFICATION.md)
- [Conditional forecast decision](FORECAST_GEOMETRIC_EVALUATION.md)
- [Audit receipt](gate-a.json) · [Clear pair measurements](gate-b.json) · [Gate receipt](results.json)

Use the existing T96 CPU environment with the pinned
[T87 dependencies](../tide-t87/requirements.txt) and
`opencv-python-headless==4.13.0.92`. From this directory:

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONHASHSEED=1
out="$(mktemp -d)"
timeout 900s python3 -B study97.py "$out/results"
python3 -B -m unittest -q test_study97
MPLBACKEND=Agg python3 -B diagnostics.py
```
