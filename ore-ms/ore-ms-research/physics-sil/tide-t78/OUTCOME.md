# T78 | Independent TIDE replication outcome

**Execution stopped at the cgroup memory-pressure guard. Scientific disposition is inconclusive.**

The single authorized 256³ FP64 attempt launched at 23:21 UTC on 14 December 2026 in `airstack-dev-372`. The live gate observed the expected GPU `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`, with no competing consumers and 48,401 MiB free shortly before launch. It verified about 17 h 09 min of workflow lifetime, zero full-memory PSI at entry, a 51.54 GB cgroup limit, 110 GB of allocated private scratch, the unused Box destination with at least 100 GB free, and the source and seed pins. The authorized exception retained HTTP 403 and left scheduler-level physical GPU exclusivity unverified. The authorization guard was validated and committed as `1ad26b3882c657a3382ffaedc0fbc3e55fa0227b` before solver initialization.

[PD release](pd-release.json) · [Scheduler exception](scheduler-exception.json) · [Launch receipt and source hashes](outcome/launch-receipt.json) · [Box archive](https://app.box.com/folder/447299980697)

## Terminal spin-up preservation

The first crossing of solver time 60 occurred at **60.0011968963**, step **29,050**. The velocity-derived turnover time was **2.25550455** solver units. The reference and initial opportunity passed the numerical entry checks. The full-state checkpoint with SHA-256 `c4e60244e4bc06a1f4030b7e1fc4fc98da838cb8feec21706d7d2682a11e9ef4` was independently verified in Box before computing physical equilibration diagnostics.

| Fixed solver-time block | Mean kinetic energy | Mean scalar half-variance | Integrated kinetic net budget | Integrated scalar net budget |
| --- | ---: | ---: | ---: | ---: |
| [40,45) | 0.61219 | 2.78368 | +0.19732 | −0.98784 |
| [45,50) | 0.70096 | 1.68232 | +0.06444 | −0.59925 |
| [50,55) | 0.66370 | 1.37751 | −0.12331 | −0.29479 |
| [55,60) | 0.50986 | 1.02959 | −0.18095 | −0.37122 |

The scalar half-variance fell in each successive block while the integrated scalar net budget stayed negative. The kinetic net budget changed sign. These observations describe spin-up equilibration. The fixed sampling schedule began at the sealed crossing.

[Terminal receipt](outcome/t0-receipt.json) · [Box read-back receipt](outcome/t0-durable.json) · [Physical equilibration](outcome/equilibration.json)

## Sampling and hard stop

| Scheduled boundary | Last native step | Native time | Cumulative accepted frames |
| --- | ---: | ---: | ---: |
| 0 turnovers | 29,050 | 60.0011968963 | 1 |
| 10 turnovers | 39,873 | 82.5580641449 | 201 |
| 20 turnovers | 50,636 | 105.1129305282 | 401 |
| 30 turnovers | 60,873 | 127.6670187487 | 601 |

The process recorded the hard stop at approximately **05:03:37 UTC on 15 December**, following checkpoint 600. The last complete cursor records **601 of 1,201 frames**, zero rejects and **four of seven checkpoints**. The last checkpoint SHA-256 was `ce31230176807486f078f5fccb3e0686036400616f9955d0abb913f8a58e4e99`.

The unchanged guard reported **cgroup pressure or memory event**. The independent 30-second monitor measured full-memory PSI avg10 up to **72.58%** near the stop, above the **1%** limit. Sampled charge reached **51.524 GB** under a **51.540 GB** limit. OOM and OOM-kill counters remained zero. These measurements establish a memory-pressure failure. The specific memory charges responsible remain unresolved.

The guarded process exited with status 2 at **05:37:51 UTC** after preserving the committed prefix. The execution archive contains **632 verified objects** across the launch, initial-state, spin-up and failure batches. Fresh Box reads of both journal tarballs matched their SHA-256 seals. An independent local audit matched all 29,050 spin-up journal entries and all 60,873 committed native journal entries to their individual receipt bytes.

For the preserved prefix, the maximum relative divergence was **1.2600 × 10⁻¹⁴**. All **31,824** recorded sampling steps met the resolution floor, with a minimum admitted-frame value of **1.53666**. The prefix kinetic and scalar relative integrated balance errors were **0.03059%** and **0.000149%**. These measurements apply only through the stop. The full-history resolution, balance and A2/A4 requirements remain unqualified.

[Hard-stop record](outcome/hard-stop.json) · [Memory measurements](outcome/memory-stop.json) · [Prefix audit and checkpoint hashes](outcome/prefix-audit.json) · [Native journal audit](outcome/native-journal-audit.json) · [Complete execution archive index](outcome/verified-archive.json) · [Outcome evidence read-back](outcome/outcome-readback.json) · [Process log](outcome/execution.log)

## Scientific disposition and M05–M08

The incomplete roster withheld Layer C classification and both frozen scoring tiers. There is no eligible estimate of zero-shot transfer or structural replication, and no scientific pass or fail for T74's band-dependent relaxation finding. `qualified_replication=false`.

M05 remains frozen. The partial run supplies no new validation for M06 perception or M07–M08 forecasts. Any later replication decision needs a separately authorized design with evidence that memory pressure remains within the guard at the accumulated publication footprint. The consumed attempt provides no authority to resume or retry.
