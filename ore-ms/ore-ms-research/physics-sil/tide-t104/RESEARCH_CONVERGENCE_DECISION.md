# Research convergence decision

**Highest-value question.** In one independently metered and time-bound
physical regime, does issue-time LWIR add useful two-second visible
transmission forecast information beyond the same RGB-only dynamic
forecast, and does the joint dynamic forecast beat joint persistence?
This isolates the earliest common unresolved physical transfer step
before arguments about task correctness, selection or VO.

| Evidence route | What it can resolve |
| --- | --- |
| Existing evidence | T86 and the readiness review document missing physical path, response and timing bindings. T90–T103 isolate several conditional software and science links. The retained corpus cannot independently answer the physical question. |
| Further mathematics | The verified likelihoods, slant-path operators and identifiability analyses define what needs measuring. A stronger derivation cannot identify the physical device response or transition from the available observations. |
| Independent recorded observations | Eligible only with independently bound calibrated spectral response, same-path transmission, exposure/delivery clocks and a defined regime. The reviewed recordings lack that joint contract. |
| Calibrated simulation | Useful for isolating model assumptions and qualifying controls. Calibration inputs and independent physical outcomes are still required to establish physical predictive transfer. |
| M12 physical validation | The existing stationary paired protocol is the direct test once reference metrology, timing, regime, custody and authorization qualify. It would answer the upstream fixed-path forecast question only. [Proposed protocol](../../M12_STATIONARY_FORECAST_PROTOCOL.md) |

**One recommended action.** Submit one Director-supplied stationary
M12 candidate dossier for **offline qualification review** against the
existing PHY-28 requirements. It should identify the responsible facility
and owner, named cameras and raw modes, an independent calibrated visible
reference and LWIR standards, surveyed common path, exposure and DAQ timing,
and a custody and uncertainty plan. This addresses the earliest actionable
evidence gap while physical execution stays deferred. The original design
requires exposure midpoint and reference-target offsets each ≤20 ms,
expanded visible reference uncertainty ≤0.02, and same-session clear
controls within 0.02 of unity. Those are design criteria awaiting metrology,
not results. [Bench dossier and stops](../../M12_BENCH_READINESS_R1.md#phy-28-qualification-decision)

PHY-28 has no INT-17 predecessor edge. MATH-24 and INT-18 retain
their INT-17 dependencies, and M13 retains upstream and authorization
gates. T104 initiates no dossier request, apparatus work, M12, M13
or new experimental milestone. [Dependency register](../../17_TASK_DEPENDENCIES.csv)
