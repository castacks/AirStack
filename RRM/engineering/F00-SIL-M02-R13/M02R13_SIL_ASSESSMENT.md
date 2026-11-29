# M02-R13 — intended motion-gate stop, one odometry measurement

2026-11-29 UTC; ore_proj; parent `d6d6015584a746d40116b09fa1fa12c2510cd2f9`. **One released corrected-R12 observation attempted; ended on MOTION_UNRESOLVED at0.21070130006410182s recorder elapsed, not an observer exception.** Child10, cleanupPASS; raw recorder3569 bytes,4 records including one actual odometry message and observation_end. No retry or further runtime query after bounded partial-file harvest.

## Scoped preflight and executed source

Current independent PD R13 release confirms availability with OSMO cancellation access for designated airstack-live-replan-ore-proj-one-gpu-4/task workspace and grants one8s/4MiB observation. Direct matching hostname bd3136cd8e5e432f-f0ef8a08b1784733, exact branch/baseline checked. Fresh bounded metadata verifies exact robot389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb and Isaac8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 running/unpaused/not restarting, unchanged images; selected MAVROS/native/Isaac/PX4 SITL processes and UDP FCU target172.31.0.200:14581, domain1/robot_1/Jazzy. No known physical-FC descriptor in selected processes. Workflow uses PD designation/current host-container association, not a new OSMO API/spec attestation. Selected simulated-chain scope only, no universal device/network-isolation claim or broad containment repeat.

Observer/session/supervisor/writer hashes match corrected offline-tested R12; fresh R13 config/output/request/source created. Actual supervisor child_source_sha256 matches final prepared child containing corrected observer. No operational F00 deployment/change; diagnostic source executed from memory in exact robot container. Capture8s maximum/4MiB, one discovery worker/cooperative2s budget, original12s supervisor16s transport and current PD stop reference recorded. No cancellation/stop demonstration or immediate-disarm guarantee inferred. Initial current-state acquisition was admitted; unchanged strict motion/unsafe-state/integrity stops apply.

## Actual odometry and early termination

The first callback was `/robot_1/odometry_conversion/odometry`, nav_msgs/msg/Odometry. Header stamp31706.809291297 (reported source domain), frame map, child_frame_id base_link. Recorded values:

| Quantity | Observed value |
|---|---|
| Position, map-frame metres |x=-0.0029962880071252584, y=0.0033496066462248564, z=-0.05281829833984375 |
| Linear velocity, reported m/s |x=0.0028906998593310022, y=0.0031236045437304924, z=0.001501940083829611 |
| Angular velocity, reported rad/s |x=0.00017618597485125065, y=-0.0014833142049610621, z=-0.004646511748433113 |
| Publisher identity |null/UNAVAILABLE/missing_or_null, explicitly retained |
| Middleware source/receive stamps |1795923089984796278 /1795923089984937251 ns, independent of source header stamp/observer receipts |

Raw orientation/covariances/wall/steady receipts and all numeric precision remain in telemetry.jsonl. Linear-speed norm is derived in result-summary.json. This is estimator-reported velocity, not independently verified simulator rigid-body motion. One sample cannot establish displacement, drift duration, steady-state bias, true ground contact or acceptance. Map z is not independently registered AGL/ground height. No conversion between header/simulation/middleware/wall domains is assumed.

Unchanged unsafe() treats any nonzero reported linear velocity as MOTION_UNRESOLVED; it recorded the sample, then returned intended child10 with counts1/end record and no exception/traceback. It did not wait for discovery (scheduled after0.5s), so the R12 discovery worker was not started and its corrected race path has no new live validation from R13. No numerical stationary tolerance was invented or gate bypassed.

Supervisor/transport0, cleanupPASS, child_reaped/proc_absent/group_absent true, no timeout/overflow/signals. Supervisor duration is separately recorded, not the sample coverage/window. One bounded exact-file harvest after positive cleanup preserved3569 bytes below4MiB. No second attempt or additional ROS/state/graph probe, SUT signal, control/parameter/goal call, restart, workflow or source modification. The existing evaluator labels incomplete/stopped capture/missing graph and unsafe observation. Its combined child-exit/cleanup flag is due to intended child10, not failure to reap/terminate.

## SIL-02/03/04 assessment

| Card | Supported observation | Missing / interpretation |
|---|---|---|
| SIL-02 |Actual typed odometry message and current selected target/config/source identity |No MAVROS State/ExtendedState, connected/armed/landed or completed topic/service discovery. No functional service call/test; other channels not proved absent |
| SIL-03 |One source-header stamp, map/base_link frame labels and middleware/receipt stamps |No progression, /clock, sensor headers, TF samples, ground registration or independent truth. Static world→map/clock/sensors from R9 remain historical; not newly measured here |
| SIL-04 |Diagnostic observer conservatively terminates on measured nonzero estimator velocity; no actuation requested |F00 readiness/guard/monitor, armed/landed, task status/authority and actual physical/simulated motion remain unmeasured. This verifies that this diagnostic stop path ran, not full F00 interlock/safe-state acceptance |

No F00 software defect is established. **M02R13-SF01** records unresolved estimator-reported motion/stationarity admission, distinct from historical landing finding M01-SF01. It is a characterization/admission issue, not an invented F00 requirement FAIL or proof the vehicle moved. Existing startup/STARTUP_DEADLINE finding remains OPEN but was not resampled in R13. No observer code patch is justified solely by a small nonzero value.

## Requirement classification and next action

M02R13_REQUIREMENT_ASSESSMENT.csv preserves all29 original fields/criteria and adds R13 evidence/limits:28 NOT TESTED/one original survey exclusion,0 PASS/FAIL. No flight stimulus/performance, full8s/zero-loss/REC-01/source-build/frozen equivalence/independent qualification claim. M01-SF01, native10s/experimental180s, physical/HIL/flight/truth/recording/independent restrictions remain. No silent merging of samples across earlier attempts into a complete run.

Next smallest engineering action is a scoped review of retained odometry conversion/configuration and available simulator truth/ground registration to distinguish estimator noise/bias from genuine simulator motion, followed by a PD-approved grounded stationarity/motion criterion tied to that evidence. If new truth/current-state samples are needed, obtain a separate minimal non-actuating release with explicit scope; do not automatically re-run this collector, invent a tolerance, weaken the gate, activate truth capture, reset guard or restart the SUT. The next complete8s observation requires resolution of this admission issue and an independent release. No further execution under consumed R13 authorization.

All raw timestamps/commands/source hashes/exits/evidence checksums retained under evidence/F00-SIL-M02-R13. Protected/history/all29/seven unrelated untracked files preserved. Stop after local commit for PD review; no push.
