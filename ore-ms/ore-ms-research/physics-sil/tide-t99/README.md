# T99 | MS² observation feasibility

**Disposition B.** The accepted T98-R short empirical baseline remains
the only executed geometric baseline. A longer segment was unavailable.
Pilot path geometry and controlled T87 transport passed numerical
checks. Recorded RGB and LWIR augmentation remain unqualified.

- [Protocol](PROTOCOL.md) · [Acquisition receipt](acquisition.json)
- [Temporal and reference qualification](TEMPORAL_AND_REFERENCE_QUALIFICATION.md)
- [Empirical evaluation boundary](EMPIRICAL_VO_EVALUATION.md)
- [Semi-synthetic feasibility](SEMI_SYNTHETIC_FEASIBILITY.md)
- [Per-frame depth hashes, support and observation receipt](results.json)

Reproduce using the existing T87 CPU dependencies and locally recovered
T98-R source and depth files. Run from this directory.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1
out="$(mktemp -d)"
python3 -B feasibility.py /root/ore-ms-artifacts/t98-r-exp048 "$out/results.json"
cmp results.json "$out/results.json"
python3 -B -m unittest -q test_feasibility
MPLBACKEND=Agg python3 -B plot.py
```
