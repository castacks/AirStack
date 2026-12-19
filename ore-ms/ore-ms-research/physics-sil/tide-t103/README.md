# T103 | Predictive information-to-decision transfer

- [Frozen exploratory protocol](PROTOCOL.md) and [protocol digest](PROTOCOL.sha256)
- [Information transfer analysis](INFORMATION_TRANSFER_ANALYSIS.md)
- [Prospective decision and classical pose evaluation](PROSPECTIVE_DECISION_EVALUATION.md)
- [Machine-readable results and paired artifact digests](results.json)

**Disposition B.** G2 changed the frozen landmark sets. Realized RGB
weakest-mode information changed +5.45% versus G0 and −4.07% versus G1,
with neither comparison meeting the materiality criterion.

T103 evaluates the original T102 top-16 landmark selections as a separate
exploratory study. It retains T102 disposition B and its failed forecast
materiality gate. The issue replay reconstructs the existing predictions and
verifies all choices in their saved order. It then hashes the issue-only
receipt before running the separate realized-outcome phase.

Use Python 3.12 and the [T102 CPU dependency versions](../tide-t102/README.md).
Use the same staged EXP-048 pilot and the original paired-score stream.
From this directory:

```sh
sha256sum --strict -c PROTOCOL.sha256
sha256sum --strict -c INPUT_SHA256SUMS.txt
sha256sum --strict -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 NUMBA_NUM_THREADS=1 PYTHONHASHSEED=1
python3 -B -m unittest -q test_study103
scratch="$(mktemp -d)"
timeout 900s python3 -B study103.py /root/ore-ms-artifacts/t98-r-exp048 \
    /root/ore-ms-artifacts/t102-results/paired-scores.jsonl "$scratch/replay"
cmp results.json "$scratch/replay/results.json"
sha256sum "$scratch/replay/issued.jsonl" "$scratch/replay/decisions.jsonl"
```

Compare the two stream digests with `issue_sha256` and `decision_sha256`
in the result. The separately sealed streams contain decision choices,
landmark diagnostics, realized geometric support, estimator statuses and
nominal pose errors. They stay with the local research artifacts.
