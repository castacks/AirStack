# T108 | Predictive navigation decision sensitivity

**Disposition C.** Frozen T107 progress dominance holds across the
supported quality domain. The retained geometric evidence supplies
no causal action-sensitive support gate. The conditional comparison
did not run.

- [Frozen protocol](PROTOCOL.md)
- [Decision sensitivity derivation](DECISION_SENSITIVITY_DERIVATION.md)
- [Observation-support criterion](OBSERVATION_SUPPORT_CRITERION.md)
- [Value-of-information evaluation](VALUE_OF_INFORMATION_EVALUATION.md)
- [Machine-readable results](results.json)

From this directory, use the existing Python 3.12 / NumPy / SciPy /
OpenCV research environment documented by [T102](../tide-t102/README.md).

```sh
sha256sum --strict -c PROTOCOL.sha256
sha256sum --strict -c SOURCE_SHA256SUMS.txt
python3 -B -m unittest -q test_verify108
out="$(mktemp)"
python3 -B verify108.py /root/ore-ms-artifacts/t107-results \
    /root/ore-ms-artifacts/t105-isaac-20261219 "$out"
cmp results.json "$out"
```

The audit checks the existing T105 archive and the complete
[T107 archived mission receipt](../tide-t107/evidence.json). It
runs no simulator, estimator or atmospheric histories. T107 remains
C. Full M11 acceptance remains open, INT-17 remains on hold, M12 HIL
remains deferred and M13 remains unauthorized.
