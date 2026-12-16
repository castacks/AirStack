# Verification and disposition

| Requirement | Result |
| --- | --- |
| Code conversion and frozen positive | Exhaustive thermal code-domain comparison, channel and rail checks, and M09 matched control passed. Synthetic T87-to-M07 detector likelihood remains unqualified. |
| Projection and first-hit support | Independent projection and path checks passed for the primary and foreground geometry control. PF1 resolved one target sample in the primary, below the existing four-sample component minimum. |
| Causality and custody | Issue CSV sealed and processed before target generation. M10 isolation denied access to scorer geometry. The synthetic clock joins the same planned 10 m path at issue and target. |
| Actual T08 admission and optional T54 | Primary unavailable. Existing positive admitted, the 4 m path mismatch rejected. Disabled, missing and invalid context preserved their baseline bytes. |
| Reproducibility and frozen code | Two fresh runs with different Python hash seeds produced identical files apart from measured software timestamps. Six T88 tests, 11 T08 tests and frozen package/source hash checks passed. |

**Disposition C.** The first blocker is the missing T87-to-M07
detector-likelihood transfer. The common PF1 projection also has insufficient
support for an A01 proposal in this fixed fixture. The outcome establishes
software conversion, projection and refusal behavior within synthetic SIL.
Physical calibration, empirical forecast skill, detector reliability,
forecast-conditioned perception benefit and VO remain outside this result.
The surveyed bench remains deferred to M12 HIL under the complete
[T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md).

**One next task for Program Director review.** Qualify the T87-to-M07
issue-code transfer on one fixed 10 m synthetic ray against an independent
reference for the expected signal and noise. Stop at a defensible transfer
with quantified residuals or an explicit incompatibility.

Raw local replays and measured software event times are retained under
`/root/ore-ms-artifacts/t88.1Luhuu/`. The 99-entry manifest SHA-256 is
`2b2876801edf17c183619f7e0e0b7978572a3fd887b6d56fc63b62115646b117`.

## Reproduce

Use CPython 3.12 and the pinned [T87 CPU dependencies](../tide-t87/requirements.txt).
Run from this directory. Frozen A01 uses Linux Landlock ABI 4 or later.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1
out="$(mktemp -d)"
PYTHONHASHSEED=1 python3 -B qualify.py "$out/first"
PYTHONHASHSEED=31 python3 -B qualify.py "$out/repeat"
cmp receipt.json "$out/first/receipt.json"
diff -qr --exclude=software-events.json "$out/first" "$out/repeat"
python3 -B -m unittest -v test_qualification
PYTHONPATH=. MPLBACKEND=Agg python3 -B plot.py "$out/projection.png"
```
