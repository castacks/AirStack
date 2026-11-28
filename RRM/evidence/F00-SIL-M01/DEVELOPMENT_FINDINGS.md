# M01 development findings
2026-11-28 UTC; baseline 57a7e900959eb3a79b734ae5816425267be7dcfe.

First new-evaluator unittest discovery ran 13 tests with one failure: test_exact_limits_and_nonzero_ground. A 10m ground offset led to floating-point subtraction rounding an exact lower hover boundary below4.7. Corrected absolute-frame bound comparisons (z >= ground+4.7; z <= ground+5.3), preserving exact criteria with no additional tolerance. Added missing-hover, unknown landed state and sparse-coverage regressions. Final16 tests PASS; exact logs are aut17-metrics.log. This paragraph records the observed development failure; the initial terminal output is not reconstructed as a raw log.

synthetic-aut17-input.json and synthetic-aut17-result.json are authored deterministic fixtures with a14s observed gap. All six sampled conditions can match while system_acceptance remains NOT_ESTABLISHED and coverage remains UNVERIFIED. This deliberately demonstrates the tool limit; neither file is flight evidence. Their CLI invocation is recorded in offline-test-results.json.

M01-SF01 is separate: protected takeoff_landing_task.cpp source ignores DISARM result before reporting LandTask success. No runtime fault demonstration or upstream change occurred. Independent MAP-006/011 terminal state proof is required.
