# M11-SIL-T54 candidate-level M10 forecast consumer

9 December 2026 UTC · ORE-MS-EXP-PER-001 · baseline `3068633ca` ·
[T53 readiness](../../physics-sil/fusion-propagation/T53_INTEGRATION_READINESS.md).

**CONTRACT PASS.** An admitted authored forecast changed one frozen A01
issue to an abstention. All fallback cases returned the exact baseline
bytes. A frozen M08 issue-only replay supplied a second admitted input
and retained the A01 decision under the test rule.

## Interface and authority

The [adapter](consume.py) operates on one already-issued A01 CSV
record at a time. The existing M10 entry point and deployment have no
dependency on this adapter. The adapter defaults to disabled. The optional
branch uses only the baseline decision, trusted bindings and T08 inputs.

| Input or output | Contract |
|---|---|
| Baseline CSV | One header and one row using the frozen decision columns `id,arm,status,x,y,p_correct,reason`. This path acts on A01 only. The trusted candidate producer must use the row ID as the T08 candidate ID and bind it to the actual proposal. |
| Trusted binding JSON | Exactly `schema,baseline_sha256,policy_sha256,candidate_identity_sha256`. Schema is `m11-sil-t54.binding.v1`. The first two digests hash the exact baseline CSV and policy bytes. The candidate digest hashes compact, sorted-key UTF-8 JSON containing exactly `candidate_id,clock_id,decision_ns,observation,path,association` from the trusted decision receipt. This pins the actual decision time, observation and reset, candidate, association and path while leaving issue and arrival validation to T08. |
| T08 context | Supply the original trusted policy and decision receipt plus the exact forecast bytes, using the [frozen T08 schemas](../../physics-sil/predictive-interface/README.md). The adapter calls the original evaluator. The optional T08 CLI admission JSON must exactly match the fresh admitted verdict, including status, reason, context and forecast digest. The adapter cannot establish the external authenticity of receipts or bindings. The caller supplies them from independent candidate and receipt custody. |
| Decision output CSV | Disabled, inadmissible, unavailable and retained contexts copy the original bytes. Withholding preserves row and arm ID, changes status to `abstain`, blanks coordinates and the original `p_correct`, and emits reason `t54_test_forecast_withheld`. A01 abstentions and absent proposals cannot be promoted. |
| Separate audit JSON | `action` is `retained`, `withheld` or `passed_through`. `reason` carries the applicable rule or refusal. `forecast_sha256` is present as a digest only when the test gate evaluates the context for an issued candidate. |

The fixed test rule withholds when at least 64 of the 128 admitted
transmission samples are strictly below 0.5. It exercises a decision
branch and supplies no physical reliability calibration. Retained rows
carry their original A01 task probability without reinterpretation.
Malformed or incomplete context has no effect on an A01 decision.

## Baseline and controls

A roster of three authored candidates was run through the unchanged M10
`model.issue` entry with the frozen deployment, using precomputed B01/B02
fixture candidates. The recorded A01 rows contain two issues and one
no-candidate abstention. The issue clock in this A01 fixture is local to
the decision stage. The separate T08 contract fixture has an authored
epoch anchored to its +2 s target and supplies the join via the trusted
binding. These fixtures exercise the software boundary.

The independent verifier invokes the unchanged T08 CLI on each raw
control, reconstructs candidate bindings, recomputes the gate via an
order statistic, and checks both exact baseline parity and the full
withheld row. It also refused a deliberately altered positive decision
after replay parity was preserved. The separate M08 control reproduces
the pinned analytic T09 issue and +2 s joint transmission row. Its
RGB marginal had 29 samples below 0.5, so A01 retained the candidate.
The samples come from the frozen forecast. The surrounding receipts
are authored software fixtures.

All **25 cases** passed. Controls cover default disabled, absent payload,
late and stale receipt, stale observation, swapped candidate and
association, changed decision clock, mismatched path/reset/epoch,
altered policy or digest, malformed or out-of-range payload, rejected or
mismatched admission, absent binding, an unrelated A01 row, and a
baseline abstention under gate-triggering context. Mutating only the
scorer-side label changed neither decision nor audit bytes. Two fresh
runs with different hash seeds matched all **191 files**. The **11 T08
tests**, frozen M05–M08 and M10 package checks, and the baseline and M08
source replays passed. [Control outcomes](evidence/controls.json) ·
[Baseline versus treatment](evidence/baseline-vs-treatment.diff)

Raw runs and the rejected audit control are under
`/root/ore-ms-artifacts/t54.7Nhmm9/`. The committed raw-manifest
SHA-256 is `81c095645af480615815eaade1998e9030493b5914c1ae6195351f79623461dd`.
[Raw file hashes](evidence/RAW_SHA256SUMS.txt) · [Package hashes](SHA256SUMS.txt)

## Reproduce offline

Run from this directory. The consumer, exercise and verifier need only
CPython 3.12.3 and the standard library. Baseline regeneration uses the
frozen experiment's NumPy 2.5.5 with one OpenBLAS thread.

```sh
sha256sum -c SHA256SUMS.txt
out="$(mktemp -d)"
PYTHONHASHSEED=1 python3 -B exercise.py "$out/primary"
PYTHONHASHSEED=31 python3 -B exercise.py "$out/repeat"
python3 -B verify.py "$out/primary" "$out/repeat" "$out/report"
cmp "$out/report/controls.json" evidence/controls.json
cmp "$out/report/baseline-vs-treatment.diff" evidence/baseline-vs-treatment.diff
cmp "$out/report/RAW_SHA256SUMS.txt" evidence/RAW_SHA256SUMS.txt
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s ../../physics-sil/predictive-interface -q

OPENBLAS_NUM_THREADS=1 python3 -B record_baseline.py "$out/baseline"
for id in 101 102 103; do cmp "$out/baseline/$id.csv" "fixtures/$id.csv"; done
python3 -B ../../physics-sil/receipt-replay/producer.py "$out" --forecast-from fixtures/m08-issues.csv
cmp "$out/forecast.csv" fixtures/m08-forecast.csv
cmp "$out/projections.json" fixtures/m08-projections.json
```

To invoke the adapter directly on the positive fixture, use distinct
decision and audit outputs. Omit `--enable-test-gate` for the default copy.

```sh
python3 -B consume.py fixtures/101.csv "$out/decision.csv" "$out/audit.json" \
  --enable-test-gate --binding fixtures/binding.json --policy fixtures/policy.json \
  --receipt fixtures/receipt.json --forecast fixtures/forecast.json \
  --admission fixtures/admission.json
```

## Scientific scope and traceability

WP06/V02/V08/V10 supplies the M08 product via INT-14/INT-15.
WP07/V05/V09/V10 exercises decision consumption at INT-16 and the
ML-20–ML-23 interface. Qualified sensor/label receipts and an independently
specified task policy still gate a paired perception experiment. INT-17
remains OPEN/HOLD and V09/V11 remain INCONCLUSIVE. T47/T34 remain HOLD,
T35 remains closed, T50 remains INCONCLUSIVE, and the T51/T52 observation
operator remains unqualified. [Scientific status](../../M11_SCIENTIFIC_STATUS.md) ·
[Requirements traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv)
