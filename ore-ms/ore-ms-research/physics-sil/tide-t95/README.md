# T95 | Independent predictive reliability replication

**Disposition D.** Both frozen maps missed the calibration gate on 192
independent moderate-contrast histories at +2 s. Atmospheric and optical
forecast scores improved over persistence, while task-score differences
stayed within the prespecified materiality band.

- [Predeclared protocol](PROTOCOL.md)
- [Predictive reliability results](INDEPENDENT_REPLICATION.md)
- [Information transfer and paired correctness](INFORMATION_TRANSFER_AND_COMPLEMENTARITY.md)
- [Summary](results.json) · [Paired histories](paired-results.jsonl)
- [Frozen inputs](FROZEN_SHA256SUMS.txt) · [Evaluation code](study95.py) · [Verification](test_study95.py)

## Reproduce

From this directory use the pinned [T87 CPU dependencies](../tide-t87/requirements.txt).
The run writes into a new output directory.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c FROZEN_SHA256SUMS.txt
sha256sum -c EVALUATOR_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONHASHSEED=1
out="$(mktemp -d)"
timeout 900s python3 -B study95.py "$out/results"
cmp results.json "$out/results/results.json"
cmp paired-results.jsonl "$out/results/paired-results.jsonl"
python3 -B -m unittest -q test_study95
MPLBACKEND=Agg python3 -B plot.py
```
