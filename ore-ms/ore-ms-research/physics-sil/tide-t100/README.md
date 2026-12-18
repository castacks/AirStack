# T100 | Predictive image information and measured geometry

- [Frozen protocol](PROTOCOL.md)
- [L1 observation models](IMAGE_DOMAIN_OBSERVATION_MODEL.md)
- [Predictive and geometric evaluation](PREDICTIVE_GEOMETRIC_EVALUATION.md)
- [Summary](results.json) · [Predictive pairs](predictive-pairs.jsonl) · [Geometric pairs](geometry-pairs.jsonl)

The fixed CPU evaluator uses the T98-R staged original images and
depth hashes plus the same OpenCV and T87 dependency environment.
From this directory:

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONHASHSEED=1
out="$(mktemp -d)"
timeout 900s python3 -B study100.py /root/ore-ms-artifacts/t98-r-exp048 "$out/results"
python3 -B -m unittest -q test_study100
MPLBACKEND=Agg python3 -B plot.py
```
