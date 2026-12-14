# T76 | Independent TIDE DNS replication

[Execution outcome](OUTCOME.md)

The single authorized attempt entered spin-up on 14 December 2026 at approximately 19:58 UTC. The [frozen scorer](SCORING.md) was committed first at `c611e13a85a0f4ab7615891e438196d3965c5a3e`. The [archive comparison](archived-overlap.json) checked all 182 T71 frame hashes and reproduced the overlapping T74 outputs to a maximum absolute difference of 1.22e-15.

The PD authorized one DNS attempt on workflow `airstack-dev-372` and accepted the residual risk from unverified scheduler exclusivity evidence for its current RTX PRO 5000 Blackwell. The release binds workflow UUID `cceca84f4f1b49468db9916bef230210`, visible device `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`, workflow expiry and the 12 h compute, 2 h preservation and 1 h margin. The [scheduler evidence](evidence/scheduler.json) retains HTTP 403 and records the PD exception. The [entry guard](../tide-t75e/launch.py) accepts this exception only for the specified workflow and device through the recorded deadline. It checks the live pod, a single RTX PRO 5000 request, visible GPU UUID and GPU occupancy. No scheduler confirmation is claimed.

## Entry and evidence

The [live preflight](live-preflight.json) at 19:57:48 UTC reported 20 h 32 min remaining, 0.00% cgroup full-memory PSI, an idle assigned device and a physically allocated 110 GB temporary scratch probe. The guarded launch checked those resources again and reserved private run scratch. The [release artifact](release.json) binds the [scoring freeze](scoring-freeze.json), seed indexes, execution guard, requested exception and named Box destination. The [initialized state](initial.json) records the effective configuration and three initial spectral-state hashes. Box contains the launch receipt and initialized-state record with SHA-256 seals. [Attempt archive](https://app.box.com/folder/447259962822)

The [earlier refusal](refusal.txt) predates the scoring freeze and consumed no attempt. Production shares the frozen integrator, native timestamps and first-crossing rules. The t=60 stationarity gate determines whether the 60-turnover sampling period may begin.
