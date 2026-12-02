# M11-SIL-T10 prospective dual-modality causal receipt acquisition

2 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11 Independent Simulator Verification · `ore-ms-orb-development` · T09 predecessor `fcce964fa`.

**BLOCKED.** The existing 10 m fixture has no producer that emits RGB and LWIR exposure events and modality-specific ray bindings on a clock shared with the environmental reset and updates. Preflight closed this acquisition route before any exposure or genuine validator submission. The recorder independently observed a transfer of the frozen M08 forecast row. Forecast arrival before either +2 s exposure remains untestable. **0/2** genuine modality receipts were submitted or admitted. [T09 replay](../receipt-replay/README.md) · [Frozen admission contract](../predictive-interface/README.md)

## Event producer preflight

| Required observable | Existing operation and recorded limit |
| --- | --- |
| Realization and update identity | The analytic adapter's `initial_state` reconstructs a seeded state under `ray10-001`. Its target `label_rows` branch advances the field for scoring. No producer publishes an independently observable reset or update ID joined to detector events. A shared CSV key identifies the same declared case. |
| RGB and LWIR exposure events | `issue_rows` writes the initial four detector codes as one CSV row. It emits no per-modality exposure interval or delivery event. At +2 s the fixture's output is analytic transmission truth for the scorer, with no target detector payload or candidate. PF1 includes t=2 s data and a 1.9 s control but lacks a qualified t=0 issue pair for E05/E06. |
| Modality-specific rays | The public fixture specifies a receiver at `[0,0,0]` and source at `[10,0,0]` metres in the receiver frame. It supplies no observed optical transforms, per-modality exposure-to-ray records, or target candidate-to-ray binding. |
| Forecast publication and arrival | Frozen M08 and the T09 producer write the issue-conditioned +2 s row to CSV. The new offline publisher observed its own real pipe write and an independent recipient observed the end of that message after reading all bytes. These events refer to the raw source row. T08 needs the exact spectral envelope and a receiver timestamp before the recorded target exposure. |
| Common timestamp basis | Fixture ticks 0 and 20 are scheduled values 2,000,000,000 ns apart. The transport uses Linux `CLOCK_MONOTONIC` with the same boot and time namespace at both endpoints. The fixture provides no observed clock event or mapping from that host clock to an exposure. |

[Analytic adapter](../../offline-geometry-m08/adapter.py) · [Pinned 10 m fixture](../../offline-geometry-m08/fixture.json) · [Forecast producer](../receipt-replay/producer.py) · [PF1 inference contract](../../m10/experiment/INFERENCE_CONTRACT.md)

## Recorder and admissible evidence

The recorder checks pinned predecessor sources and records the closed acquisition preflight. In the bounded transport check it reuses the T09 issue-only replay for `ray10-001` and relays the exact conditioned joint +2 s source CSV. The publisher samples the host clock immediately before writing and after flushing a local pipe. A separate process reads through EOF and samples its own clock before persisting the received bytes. The event schema carries event type, process ID, host clock epoch digest, observation time, payload byte count and SHA-256. The publication event also includes the observed write start. Host epoch identity is derived independently from the Linux boot ID and time namespace at both endpoints. The recorder emits only the two supported transport event types. Issue and target labels, schedule ticks and expected modality outcomes supply no recorded event timestamps. [Recorder](record.py) · [Event schema](event.schema.json)

The independent audit reconstructs both digests from the retained bytes and verifies that publication write completion preceded the receiver's EOF observation in the same epoch, with distinct processes. The receiver obtained all **2,624 bytes** unchanged, matching the frozen T09 row with SHA-256 `1fed368f2260e571c479e28b09dd4a7450eb51b87e851987246af422a94d579e`. A fresh repeat produced identical payload bytes, T09 controls and normalized audit. Each invocation records its actual host timestamps and process IDs. These are transport observations on the host clock. [Independent audit](verify_capture.py)

Frozen T08 was exercised using the existing T09 control inputs. Both authored matched cases were admitted. All **14 invalid controls** withheld forecast eligibility. Ten inconsistent receipts were `REJECTED`, and four stale or unwitnessed receipts were `UNAVAILABLE`. The independent T09 audit checked the raw defects and validator outputs. The T10 audit additionally refused altered payload bytes, a false clock epoch, shared process identity and inverted clock order in focused tests. All **3 T10, 4 T09 and 11 T08 tests** passed. Frozen M05–M11 package manifests and the T09 evidence seal verified. No change was made to M08, M10, the 10 m fixture, or T08/T09 code.

The evidence is retained under `/root/ore-ms-artifacts/m11-sil-t10.whda9uU3`, including both raw event captures, the untouched forecast payload and validator controls. The 190-entry `SHA256SUMS.txt` has digest `74189f2e90dcb47ece3a1bb788ee7ab1e1496cfee85893ba37feb53c8161dba0`. [Input hashes](INPUT_SHA256SUMS.txt) · [Focused tests](test_record.py)

## Exact T09 traceability

| M11 assignment | Originating requirements and official WBS |
| --- | --- |
| **WP04 · V02, V06** | M05-R01 → MATH-11/MATH-13, M05-R02 → MATH-12, M05-R03 → MATH-14, M05-R04 → MATH-09/MATH-13, M08-R01 → MATH-21/ML-10. |
| **WP06 · V02, V08, V10** | M07-R01 → MATH-15, M07-R03 → MATH-16/INT-13, M07-R04 → MATH-15/INT-13. M08-R01 → MATH-21/ML-10, M08-R02 → MATH-21/INT-14, M08-R04 → MATH-21/ML-12, M08-R05 → ML-12/ML-13, M08-R06 → ML-11/ML-13, M08-R07 → INT-14/INT-15. M09-R01 → PHY-26/ML-14, M09-R02 → MATH-22, M09-R04 → PHY-26/ML-15, M09-R05 → MATH-22/ML-19, M09-R06 → ML-17/ML-18. MATH-23 covers discrepancy and uncertainty. |
| **WP07 · V05, V09, V10** | `ML-20 ← ML-19`, `ML-21 ← ML-20`, `ML-22 ← ML-21`, `ML-23 ← ML-22`, `INT-16 ← INT-15, ML-22`. T10 addresses the proposed receipt input boundary. |
| **Supporting WP05 · V02, V07** | M01 R05, M05-R05 → MATH-09, M06-R01 → INT-09/INT-10/INT-11/INT-12, M06-R02 → PHY-22/INT-09, M06-R03 → PHY-22/PHY-27, M06-R04 → PHY-22/PHY-27/ML-07. |

The inherited chain is `INT-13 ← INT-12, MATH-16`, `INT-14 ← INT-13, MATH-21`, `INT-15 ← INT-14, ML-13`, `MATH-23 ← MATH-22`, and `INT-17 ← INT-16, ML-23`. T09's AC02, AC03–AC06, AC10, AC11, AC15, AC17, AC19 and AC21 dispositions remain in force. [T09 traceability](../receipt-replay/README.md#exact-t08-traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv) · [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md)

## Reproduce

Run from this directory on Linux with CPython 3.12.3 and the standard library. The audit's scientific verdict is independent of command success.

```sh
export PYTHONDONTWRITEBYTECODE=1
out="$(mktemp -d)"
python3 record.py run "$out/run"
python3 verify_capture.py "$out/run"
python3 -m unittest discover -s . -v
python3 -m unittest discover -s ../receipt-replay -v
python3 -m unittest discover -s ../predictive-interface -v
```

**Next M11 gate.** Require an independently reviewable producer for one existing 10 m realization before reopening receipt admission. It must log both modalities' issue and +2 s exposure and delivery events, bind each ray and candidate to the observed reset and updates, and put those events and the actual forecast-envelope receipt on a common clock. Only that bundle can be taken to the frozen dual-modality T08 admission gate.

M11-R1 remains conditionally accepted. V09/V11 remain **INCONCLUSIVE**, R4 cadence **FAIL**, and INT-17 **OPEN / HOLD**.
