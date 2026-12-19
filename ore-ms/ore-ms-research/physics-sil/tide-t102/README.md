# T102 | Predictive geometric measurement information

- [Frozen protocol](PROTOCOL.md) and [protocol digest](PROTOCOL.sha256)
- [Geometric information derivation](GEOMETRIC_INFORMATION_DERIVATION.md)
- [Estimator interface](ESTIMATOR_INTERFACE.md)
- [Predictive information evaluation](PREDICTIVE_INFORMATION_EVALUATION.md)
- [Result and paired-score digest](results.json)

**Disposition B.** Pose information passed mathematical verification. G2 did
not clear the 5% materiality gate, so the prospective pilot comparison was withheld.

The bounded CPU comparison uses the frozen T98-R pilot and the T101
issue code packets. See the [archive and source receipts](../tide-t98/TARGETED_RECOVERY.md).
Restore only the 151 members named in the T98-R integrity manifest,
verifying the complete existing EXP-048 archive and each restored member
before rerunning `pilot_eval.py`. The evaluator checks the staged source
manifest, clock and image hashes, and the 25 frozen depth file hashes.
T101 replay uses stored issue codes and checks exact posterior mass hashes.

Reproduce on Python 3.12 with NumPy 2.5.5, SciPy 1.18.1,
opencv-python-headless 4.13.0.92 and miepython 3.4.0. From this directory:

```sh
sha256sum --strict -c PROTOCOL.sha256
sha256sum --strict -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONHASHSEED=1
python3 -B -m unittest -q test_study102
scratch="$(mktemp -d)"
timeout 900s python3 -B study102.py /root/ore-ms-artifacts/t98-r-exp048 "$scratch/replay"
cmp results.json "$scratch/replay/results.json"
sha256sum "$scratch/replay/paired-scores.jsonl"
```

Compare the paired-score SHA-256 with `paired_scores_sha256` in the
tracked result. The paired score stream stays with local research
artifacts. Numerical reproducibility targets the pinned CPU environment.
