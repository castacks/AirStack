# End-to-end verification

| Stage | Actual result |
| --- | --- |
| Issue and forecast | The T90 provider regenerated the committed posterior byte for byte using the fixed 10 m issue. ESS 170.20 out of 2,048. The process completed before generating any candidate raster. |
| Frozen M09 | The legacy matched control emitted atmospheric marginals in three modes. The T87 issue abstained via `domain_unknown`. |
| PF1 positive | B01 and B02 proposed (16,12) with support of nine pixels each. Both match the independent target center exactly and their center ray corresponds to the 10 m issue ray. |
| PF1 negative | Neither frontend proposed a component and isolated A01 abstained with `no_candidate`. |
| Frozen A01 positive | The raw proposal agreed with the center, but the issued decision abstained with `unqualified_score_bin` and blank correctness probability. A read-only replay of the isolated proposal stage confirmed that score 0.57615 falls into bin 5 (0.5–0.6), which has no probability mapping. This diagnostic followed the primary result and changed no decisions. |
| Frozen T08 | `UNAVAILABLE / missing_candidate_path`. An unissued proposal cannot supply an A01 path. The T90-conditioned scenario product also has no authority under the nominal T08 provider and spectral mapping. No publication or arrival receipt was created. |
| Frozen T54 | Disabled and missing context preserved the primary A01 bytes. An independent frozen-fixture path mismatch was rejected and preserved its own baseline bytes. |

The synthetic exposures and decision times are in the [receipt](receipt.json).
Actual monotonic software event times are kept in the run directory and used
only for stage ordering. Isolated A01 denied access to scorer labels. The
scene followed the prespecified protocol. Thresholds and calibration used
the frozen deployment. Two hash-seed replays, focused tests, 11 T08 regression tests
and frozen package checks passed.

**Disposition C.** Retuning M09 cannot yield a spatial proposal under its
forecast-only architecture. The separate PF1 software check produced
proposals, but the frozen A01 qualification veto and absent nominal T08
provider approval leave the downstream chain incomplete. M12 HIL physical
calibration remains deferred under the [T86 register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md).

**One next action for Director review** — Authorize a separately qualified
T87-domain A01 calibration for the observed proposal score bin, using
independent paired task labels and PF1 as the candidate producer. Preserve
M09 as an atmospheric forecaster and keep the existing frozen decisions as
the baseline.

## Reproduce

Use the [T87 CPU dependencies](../tide-t87/requirements.txt) on Linux with
Landlock ABI 4 or later. Run from this directory.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1
out="$(mktemp -d)"
PYTHONHASHSEED=1 python3 -B run.py --domain t87-t89-pf1-software-v1 "$out/first"
PYTHONHASHSEED=31 python3 -B run.py --domain t87-t89-pf1-software-v1 "$out/repeat"
diff -qr --exclude=software-events.json "$out/first" "$out/repeat"
cmp receipt.json "$out/first/receipt.json"
python3 -B -m unittest -q test_qualification
```
