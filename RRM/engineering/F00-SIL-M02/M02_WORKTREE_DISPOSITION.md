# M02 worktree and interrupted-work disposition
2026-11-28 UTC; branch ore_proj; expected and actual entry HEAD65e10542f58ce69d74be6be85023e7733ec0175f. Origin https://github.com/castacks/AirStack.git. Index/tracked worktree clean at entry; seven untracked M04B-2 files in the two directories below. No mismatch, overwrite, deletion or history rewrite.

## File-level inspection — preserved, not adopted or executed

| Existing file | Bytes | SHA256 | Disposition | File-level evidence / permitted reuse |
|---|---:|---|---|---|
| `RRM/engineering/F00-STARTUP-M04B-2/DESIGN_SPEC.md` | 1407 | `d5c6e77e117914e6501d28cfad1b1bda03504da8624ece1d33e046cf0357341d` | Relevant but requiring correction | Old WIP plan at b13ce09; rebase its useful identity/provenance questions onto current M02 cards. No implementation exists here; do not resume broad watch/deployment work automatically. |
| `RRM/evidence/F00-STARTUP-M04B-2/osmo-workflow-help.command.json` | 393 | `c4f62db85d24d97d13f695166fe14e1d2ea0fd5ee5e8f154ccbeb392df9b1617` | Relevant and reusable for F00 verification | Bounded CLI-help command record, exit0; capability syntax only, not login/authority or workflow identity. |
| `RRM/evidence/F00-STARTUP-M04B-2/osmo-workflow-help.stderr.txt` | 0 | `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855` | Relevant and reusable for F00 verification | Empty stderr; retain as integrity companion, no independent readiness conclusion. |
| `RRM/evidence/F00-STARTUP-M04B-2/osmo-workflow-help.stdout.txt` | 1336 | `613498022f1205b6f70038d9b310cc2b231df2495069e8fe47c86c104a4dd887` | Relevant and reusable for F00 verification | CLI operation descriptions only. Mutating verbs listed are not permission to invoke them. |
| `RRM/evidence/F00-STARTUP-M04B-2/workflow-list.command.json` | 586 | `3a9363fc4c4f07b7c6e34a01d3369cd7fb4894590013a2dc28565dff86d49a8e` | Relevant and reusable for F00 verification | One bounded name-filtered metadata attempt, exit2. Filter text is not a submitted workflow ID. |
| `RRM/evidence/F00-STARTUP-M04B-2/workflow-list.stderr.txt` | 0 | `e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855` | Relevant and reusable for F00 verification | Empty stderr; failure is in stdout and recorded exit2, not a successful query. |
| `RRM/evidence/F00-STARTUP-M04B-2/workflow-list.stdout.txt` | 72 | `fe727be1ecc25b247450977711e79e74ef38fb9c580b817b6ffb7268a607a169` | Relevant and reusable for F00 verification | Must login first / code1: negative authentication evidence for that earlier attempt; no workflow/spec/digest returned. No new login/query attempted in this preparation. |

Six records are relevant/reusable as historical command evidence; the WIP plan is relevant but needs current-M02 correction. None is classified unrelated or insufficiently understood. All remain untracked in their original locations and are excluded from the M02 commit. Referencing these records here does not incorporate them as qualified current runtime evidence or execute their commands. No actual OSMO identity is recovered from them.

## Required context and applicable assets

Read the corrected roadmap/status and M01, M02A/R1/R2, M03, M04A, M04B-0 and M04B-1 handoffs. Their original dispositions/evidence remain immutable. This directive supersedes the prior audit-only work scope for preparation; it grants no live execution.

| Retained asset | Reuse in actual F00 tests | Important limit |
|---|---|---|
| F00-SIL-M01 integration map,29-row matrix and campaign | Source contracts, AUT17/AUT16 criteria and existing task/control allocation | Original authority/frozen R4 equivalence not established; legacy card numbering crosswalk required |
| M02A/R1/R2 identities, probe and m02a_owned_client.py | Target continuity and12s owned diagnostic cleanup for the proposed first observations | R2 state is historical; first/last probe not zero-loss; direct-Docker stop proposal is superseded/unapproved |
| M03 chronology and accepted M04A_REVIEW_CORRECTION.patch | Diagnose co-start dependency miss and exact one-shot startup gate candidate | Use M04A Jazzy logging amendment. No deployment or reset of old failed guard; source/native10s unchanged |
| M04A development package and M04B-1 capture.py/record_ros.py | Actual software-dependent package/recorder behavior qualified in isolation; prepare one short read-only capture | Fake guard/native outputs are not F00 execution or typed transaction evidence; do not use the launch driver for this initial observation request |
| f00_aut17_metrics.py and its existing tests | Offline normalization/schema and sampled AUT17 calculations | No direct ROS conversion, full-window loss/independent-truth admission or system acceptance supplied |
| Existing physical_truth.py, contact/timing capture, pose comparison | Candidate independent truth/contact/timing sources for later approved measurement | Not activated here. Simulator env ISAAC_SIM_TRUTH_DIR is empty; enabling capture/starting a recorder is a separately authorized runtime action |
| B0/B1 workflow proposal, run_trial.py/launch_observed.py/bundle | Review references for later specifically approved corrected fresh startup | Not promoted operational procedures. Submitted OSMO identity, stop, watch and native provenance remain entry conditions; no generic infrastructure expansion |

Only the five required M02 documents, directly necessary request/identity/validation evidence, handoff and PROJECT_STATUS are prepared. No new guard host, mission executor, image, model worker or flight-control code. Roadmap phase plan is unchanged; active test numbering is clarified in M02_INITIAL_TEST_PROCEDURES.md.
