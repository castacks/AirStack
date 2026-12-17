# Calibration and admission

The opt-in deployment preserves PF1 candidate extraction, A01 weights,
the frozen dependence model, ten score bins and the 0.4 cutoff. It replaces
only A01's bin-to-probability mapping. The 96 independent noise seeds per
scene in each split are independent **conditional on** three fixed scene
templates and one fixed nominal atmosphere. RGB, LWIR and A01 share each
paired opportunity. There are no independent draws of camera parameters,
geometries or atmospheres. The hidden control uses the existing foreground
material at 4 m with a geometrically complete target cover. Label custody
remains outside isolated inference.

| Metric | Calibration | Holdout |
| --- | ---: | ---: |
| Opportunities (present / absent / hidden) | 96 / 96 / 96 | 96 / 96 / 96 |
| Bin 5 correct proposals / total | 96 / 96 | 96 / 96 |
| Bin 5 observed correctness, 95% Wilson interval | 100% (96.15–100%) | 100% (96.15–100%) |
| Bin 5 assigned probability | 0.98980 | 0.98980 |
| A01 issuance coverage / abstention | 33.33% / 66.67% | 33.33% / 66.67% |
| A01 selective risk, 95% Wilson interval | 0% (0–3.85%) | 0% (0–3.85%) |
| False issues in each negative stratum | 0/96 (upper 3.85%) | 0/96 (upper 3.85%) |
| Missed targets / mean issued localization error | 0/96 / 0 px | 0/96 / 0 px |
| Proposal-conditional Brier / ECE | 0.000104 / 0.01020 | 0.000104 / 0.01020 |

In holdout, RGB B01 and LWIR B02 each had 96/96 correct proposals,
no false proposals on either negative stratum, and no missed targets.
Their contrast scores have no assigned correctness probabilities. The
unfiltered A01 proposals and the calibrated decisions coincide in this
fixture. Frozen A01 issued zero and has undefined selective risk here.
The coverage reported above uses all 288 holdout opportunities. Full
per-arm denominators and all ten bin supports are in the [calibration
record](calibration.json).

![Holdout correctness and observed risk–coverage points with 95% Wilson intervals](calibration.png)

## Primary replay after qualification

The T90 issue cut off at synthetic time 1.000 s. Actual computation
reproduced the conditioned posterior with ESS 170.20 before generating
the current raster. The candidate exposure ended at 3.000 s, was
available at 3.003 s and A01 issued at 3.005 s. Both frontends and the
issued A01 center match (16,12) on the declared 10 m ray. Actual frozen
T08 validated the candidate path and returned
`UNAVAILABLE / missing_forecast`. The provider in the retained nominal
policy is the frozen M08 product. T90 changes the observation likelihood
and uses a different spectral mapping for its direct-transmission
marginal. The T90 product was withheld from publication to that policy.
There was no forecast arrival or forecast-conditioned decision.
[T08 contract](../predictive-interface/README.md) · [Primary receipt](admission.json)

Frozen T54 preserved the issued A01 bytes in disabled and missing-context
runs. The independent nominal-policy path-mismatch control was rejected
and its baseline bytes preserved. M09 remains the frozen atmospheric
forecaster and did not produce the candidate.

## Reproduction

Use the pinned [T87 CPU dependencies](../tide-t87/requirements.txt) and
Linux Landlock ABI 4 or later.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1
out="$(mktemp -d)"
PYTHONHASHSEED=1 python3 -B study.py --calibrate-t87 "$out/first"
PYTHONHASHSEED=31 python3 -B study.py --calibrate-t87 "$out/repeat"
diff -qr --exclude=software-events.json "$out/first" "$out/repeat"
for file in calibration.json deployment.json admission.json evaluation.json; do
  cmp "$file" "$out/first/$file"
done
python3 -B -m unittest -q test_calibration
MPLBACKEND=Agg python3 -B plot.py
```

The two runs matched except measured software timestamps. Local raw
outputs are retained under `/root/ore-ms-artifacts/t92.Mo3lkC/`.
