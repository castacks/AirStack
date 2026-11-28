# M01 offline validation results
2026-11-28 UTC; branch ore_proj; baseline tested57a7e900959eb3a79b734ae5816425267be7dcfe plus new M01 files. Exact UTC run timestamp, commands, environment, logs and exit codes: offline-test-results.json.

| Validation axis | Result | Scope |
|---|---|---|
| (a) Source/integration trace |29 original mapping rows,50 initial+4 supporting source entries | Current implementation mapped; original frozen identity unresolved; no loaded-binary equivalence |
| (b) AUT17 evaluator |16 tests PASS; first development run1/13 failed then corrected | Synthetic sampled numerical/Boolean/identity/windows and exclusive-output checks |
| (c) Reused tooling |49 H/I +20 configuration +6 pose +8 timing =83 tests PASS | Guard reference, local journal/adapters/static config, protected-transfer offline analysis. No production ROS execution |
| (d) Control/integrity | M01 validator PASS;1871 protected entries checked | All29 exact criteria preserved; prior RRM evidence unchanged; no acceptance PASS |

Total99 offline tests PASS,0 current failures. No SIL episode, flight, HIL or physical validation occurred. Runtime readiness and historical/system acceptance remain NOT_ESTABLISHED. Synthetic CLI output demonstrates that sampled checks can match with an unqualified14s gap; it cannot serve as continuous-compliance evidence.

Native authority-header test not run because c++/g++/gcc/clang++ absent in host PATH. Broad transfer suite not invoked because Pydantic/NumPy/pytest are absent; no installs or container exec attempted. These are test-scope limits, not assertions that the existing robot image is unusable.
