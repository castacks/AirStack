# T96 | VO-specific geometry and observation modeling

**Disposition C.** The classical two-view evaluation ran on all 32
histories. Clear and fog-only correspondences failed the independent
2 px geometry check, and trajectory-level VO remains unsupported.
- [Frozen protocol](PROTOCOL.md)
- [VO observation model and interface audit](VO_OBSERVATION_MODEL.md)
- [Baseline evaluation and forecast diagnostics](VO_BASELINE_EVALUATION.md)
- [Results](results.json) · [Paired measurements](paired-results.jsonl)
- [Evaluator](study96.py) · [Frozen source hashes](SOURCE_SHA256SUMS.txt) · [Tests](test_study96.py)

The CPU evaluator uses the [T87 dependencies](../tide-t87/requirements.txt)
and `opencv-python-headless==4.13.0.92` in an isolated Python 3.12
environment. Run from this directory.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
sha256sum -c INTERFACE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONHASHSEED=1
out="$(mktemp -d)"
timeout 900s python3 -B study96.py "$out/results"
python3 -B -m unittest -q test_study96
MPLBACKEND=Agg python3 -B plot.py
```
