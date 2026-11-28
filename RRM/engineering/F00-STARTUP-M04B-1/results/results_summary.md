# M04B-1 design-plan results
2026-11-28 UTC; ore_proj; base53fb6b5da7b7274b4fac8c84a4ac8236adb06988. Exact fixture/process timestamps in raw JSONL, PROFILE_RESULTS and QUALIFICATION_RESULTS; code/artifact hashes in provenance/SHA256SUMS.

| Design section | Result | Evidence |
|---|---|---|
| (a) Owned210s profile | PASS7 cases. TERM210.009447532s,KILL211.015560628s,finished211.042229510s. Real child reaped/proc/group gone; unrelated sentinel survived; failed existence check injected and correctly rejected | PROFILE_RESULTS.json and per-case request/stdout/result files |
| (b) Full ROS/launch capture | PASS9 accepted cases. Final isolated205.010891s,47,221 callbacks, gate169.578669s then one symbolic native. Native transaction/status synthetic, service calls0 | QUALIFICATION_RESULTS.json; final long raw compressed JSONL and exact launch IO; initial contaminated run INVALID and retained |
| (c) Safety/error/release | PASS10 unit tests plus real interrupted observation. Incomplete/overflow/interrupted capture rejected; observer failure does not shut graph; no unreleased action | offline-tests-qualified.log; RELEASE_REJECTION.json; runtime/pre-ready cap and interruption results |
| (d) Provenance/delivery | PASS deterministic source archive/safe extraction and accepted development-install reconciliation. Native build and OSMO identity unresolved | PROVENANCE_AND_DELIVERY.json; source bundle; PROVENANCE_AND_BUDGET.md |
| (e) Preservation/review | PASS protected source/history/original29 cells/SF01. Runtime deployment/execution BLOCKED | INTEGRITY.json; handoff; SINGLE_TRIAL_PROCEDURE.md |

Initial fixture-path/capacity/OpenBLAS/domain/wait failures remain raw evidence; corrected results are separate. No operational SUT/image/workflow action or original F00 acceptance/flight claim.
