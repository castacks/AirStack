# T76 | Release held at the scoring gate

**No attempt started** · 14 December 2026 UTC · [PD release artifact](release.json) · [Launch refusal](refusal.txt)

The PD authorized one DNS attempt on workflow `airstack-dev-372` and accepted the residual risk from unverified scheduler exclusivity evidence for its current RTX PRO 5000 Blackwell. The release binds workflow UUID `cceca84f4f1b49468db9916bef230210`, visible device `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`, workflow expiry and the 12 h compute, 2 h preservation and 1 h margin. The [scheduler evidence](evidence/scheduler.json) retains HTTP 403 and records the PD exception. The [entry guard](../tide-t75e/launch.py) accepts this exception only for the specified workflow and device through the recorded deadline. It checks the live pod, a single RTX PRO 5000 request, visible GPU UUID and GPU occupancy. No scheduler confirmation is claimed.

## Live preflight

| Check | Observation at 19:33:05 UTC |
|---|---|
| Workflow | RUNNING. **20 h 57 min 37 s** remaining before 15 December 16:30:42 UTC. |
| GPU and simulator | 48,401 MiB free on the expected UUID, no compute consumers. The simulator container contained no Kit or live PX4 process. |
| Cgroup memory | Full-memory PSI avg10 **0.00%**, 24.77 GB charged against 51.54 GB, 26.77 GB raw headroom, zero OOM or OOM-kill events. |
| Private scratch | Physically reserved **110,000,017,408 bytes** in the workspace and released the test allocation after entry was held. |
| Box | **674,734,526,903 bytes** free. The new destination `ore_ms:ore-ms/ore-ms-research/T76-37220261214A1` was unused. T75E's verified 100 GB transfer projection is 70.3 min. |
| Provenance | Frozen protocol, design and T75A exporter hashes verified, as were all 569 publisher ZIP members. Seed nonuse passed against the pinned execution and archive indexes in their recorded scope. The archived T71 D1–D4 receipt matched the Box SHA-256 manifest. |

The [machine-readable preflight](preflight.json) includes exact measurements and source hashes. The [release manifest](release.json) pins the seed indexes, output plan, source and wrapper code, and each gate receipt. It carries the PD's authorization and remains ineligible for execution while the scoring gate is unresolved.

## Scientific entry blocker

The [T75 release rules](../tide-t75/README.md) require the analysis implementation and decision rules to be pinned before target scalar outcomes are exposed. The [T74 implementation](../tide-t74/analyze.py) covers the T71 182-frame comparison. The repository and available release evidence lack a frozen T76 implementation and validation receipt for Tier 1 zero-shot transfer, Tier 2 development-only fitting and holdout testing, and the locked ESS, paired block bootstrap and decision screens. The [scoring gate receipt](evidence/scoring.json) records that gap. The guarded entrypoint returned exit 2 at scoring before creating an attempt. The single PD-authorized attempt is unconsumed.

There are no run-generated checkpoints, frames, numerical qualification measurements or scientific results. The dedicated Box destination remains unused and the planned [1,201-frame, seven-checkpoint roster](../tide-t75e/production-plan.json) remains a plan.

**Next scientific milestone** is to implement and validate the two T76 scoring tiers on synthetic or previously qualified data, pin the implementation against the frozen T75 protocol, and re-evaluate the live entry gates before using the authorized attempt.
