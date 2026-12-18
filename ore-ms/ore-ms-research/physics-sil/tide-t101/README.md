# T101 | Measurement-conditioned image information

**Disposition B.** Measurement-conditioned M08 retained material RGB
gradient-energy gains at short and intermediate horizons. The long
horizon remained unresolved at the predeclared materiality threshold.

- [Frozen protocol](PROTOCOL.md)
- [T90 measurement and likelihood mapping](ATMOSPHERIC_MEASUREMENT_MODEL.md)
- [Predictive evaluation and posterior diagnostics](MEASUREMENT_CONDITIONED_EVALUATION.md)
- [Summary scores](results.json) · [Per-issue posteriors](posterior-issues.jsonl) · [Paired scores](paired-scores.jsonl)

Run from this directory with the existing T98-R OpenCV and T87
dependencies and staged pilot data.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONHASHSEED=1
out="$(mktemp -d)"
timeout 900s python3 -B study101.py /root/ore-ms-artifacts/t98-r-exp048 "$out/results"
for f in results.json paired-scores.jsonl posterior-issues.jsonl; do
  cmp "$f" "$out/results/$f"
done
python3 -B -m unittest -q test_study101
MPLBACKEND=Agg python3 -B plot.py
```
