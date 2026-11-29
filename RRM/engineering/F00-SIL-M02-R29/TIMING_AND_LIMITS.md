# R29 timing and stall contract

This is a narrow isolated timing/progress revision of R27, not a replacement F00 control or recorder platform. Same PhysX getter source, frame/unit contract, exclusive bounded JSONL, hash/sequence/end validation and exact request/vehicle binding are retained. r27_integrity.py is the unchanged hash-checked R27 module; its vector/unit/getter functions are reused. Operational pegasus_app.py/physical_truth.py/F00 safety code remain unchanged. Integration patch is unapplied.

## Clock semantics

sim_time_s is the engine-step timestamp supplied after world.step. epoch binds its reset instance. No second identical simulator timestamp is created or called freshness. Strictly advancing per-callback step timestamps and bounded recorded sim gaps detect repeated/regressing steps. PhysX does not expose a separate acquisition timestamp through this getter API, so native backend content age remains unverified even if getters are quick. Existing base.max_age_s is retained only for R27 schema provenance; v2 does not use it as a runtime freshness verdict or convert it to a wall threshold.

Host CLOCK_MONOTONIC, bound to the same kernel boot ID in producer/observer, records acquisition_start/end, serialization_start/end, write_start/end, full acquisition-to-durable-commit end, last successful commit, last simulator sample, capture/attempt/stage start and failure time. Wall epoch stamps are provenance only; no subtraction from simulator or monotonic times. Different sim and host rates are allowed. Wrong boot/clock ID, monotonic regression or simulator duplicate/reset fails. A stalled simulator callback cannot update progress, so independent observer detects it without needing another sample() call.

The sample and its following commit receipt bind getter/serialization/write times. The end record contains per-sample durable receipt-completion times and total acquisition-to-commit latency, sums/maxima and all-journal I/O totals before end. Final I/O totals/time are in the externally observed terminal status. End serialization cannot include its own future completion time; the separate observer binds the actual final journal hash, exact contract hash, final timing/status and its poll progress. verify_journal() returns STRUCTURALLY_VALID_ONLY, never healthy freshness. verify() additionally requires a matching successful independent watchdog result, final counters/timing and no observer gap. Not a cryptographic signature or REC-01 executor-survival/power-loss qualification.

## Limits and source

| Limit | Binding | Basis/status |
|---|---|---|
| recorded sample period |0.1s|R27 nominal≤10Hz; actual gaps measured |
| max records/bytes |128 /3MiB|R27; includes new receipts/end; reserve4096bytes before non-end writes |
| capture budget |8s|R27; complete close must occur within7.5–8s producer interval, final write observed within8.5s; actual sample span reported, not exactly8s |
| startup allowance |0.5s from independent observer arming to first durable sample|Conservative reuse of R27max_gap_s as diagnostic progress envelope; no new F00 performance criterion |
| producer and observer progress |0.5s|R27gap envelope; no-first, delayed first durable commit and late observer return cannot be hidden by later progress |
| acquisition /serialization /write /total commit latency |Explicit required numeric PD-bound values, each≤0.5s; total≥each component|R27 supplied no per-operation wall-latency acceptance values. Template uses null and refuses operational admission. No conversion of sim max_age_s. |
| CPU/RSS acceptance |Not specified in R27; measure in live trial, PD must define bounds if pass/fail is wanted|Do not invent thresholds or equate memory/CPU to per-record wall latency. Existing byte and duration bounds are not process RSS/CPU quotas. |

Fixture values (acquisition0.05, serialization0.02, write0.05, total0.15s; healthy real-process fixture0.2/0.2/0.2/0.4s) are labeled FIXTURE_ONLY and never copied as production defaults. Adapter and future trial entry refuse a missing PD: decision binding; a string alone is not approval evidence, the actual directive/configuration hash must be retained. Filling legitimate missing limits is part of the single later activation decision, not a new infrastructure milestone.

Observer polls at min(sample_period, minimum stage limit/4), latches any missed progress/phase/total deadline or poll gap. Detection occurs at the first scheduled poll after crossing a limit; no hard real-time scheduling guarantee is asserted. It writes abort/result to its isolated directory, disables its request on exit and never signals/restarts the SUT. A blocked syscall cannot be interrupted by Python; independent FAIL/missing attestation prevents false success, while operator-controlled process stop/rollback needs explicit live authorization. Missing/corrupt progress, no first sample, incomplete shutdown, failed write or aborted capture never receive a healthy verifier result. No automatic retries. No-first/phase failure leaves attempted/committed counts and failure stage/time where storage permits; abrupt exit leaves incomplete journal and externally failed/missing result.
