# M02A grounded SIL characterization: preflight STOP
2026-11-28 UTC. Starting source/branch: `f579e001545407006d5a677812da21c76e747f0f`, `ore_proj`; origin castacks/AirStack; working tree/index clean at entry. Conditional prospective SUT designation D-M01-01 accepted. **M02A stopped at preflight; SIL-01/02/03 runtime characterization remains incomplete. M02B flight entry is BLOCKED.**

## Execution and stop decision
The PD authorizes grounded observation only after preflight establishes target, grounded/disarmed state, no competing authority/unexpected actuation, bounded acquisition and verified containment/stop. Passive Docker metadata, process listings and bounded existing log tails were acquired first. They verify the same observer/daemon/container/image identities recorded in M01 and expected robot/Isaac/PX4 processes. They do not establish contemporaneous vehicle state or exclusivity.

The process/log acquisition ran at **18:41:43.895315–18:41:44.123424 UTC**. The available PX4 `Ready for takeoff!` statement is timestamped **17:01:56.426193935 UTC** and GCS ground-reference lock **17:01:55.171617915 UTC**, roughly 100 minutes earlier. Neither is a fresh Boolean disarmed or ON_GROUND observation, and even a fresh readiness sentence would not replace those fields. No MAVROS State/ExtendedState or physical pose/velocity sample was acquired. No current critical telemetry stream was measured as stale; the available historical log statements simply cannot establish current state. No freshness threshold was invented.

GCS `action_relay_no` and `foxglove_bridge`, robot controllers, planners and DDS routers are present. This does not prove active competing goals or unintended actuation; it leaves exclusive command authority and pending goals unverified. Both inspected robot/Isaac containers are privileged, GPU-enabled and share the bridge with GCS. This is not itself a demonstrated containment breach, but effective approved target isolation and a verified applicable stop owner/procedure are unestablished.

Therefore the directive's preflight condition is unmet. **No container exec, ROS participant/subscriber, parameter/service request, graph/action query, simulator command or further runtime-facing query was issued after this decision.** All subsequent work analyzed saved evidence and existing host source/installed files. Historical G0 was not used to stop authorized work. The stop follows the current M02A conditional authorization itself.

## Actual commands and evidence bounds
Evidence directory: `RRM/evidence/F00-SIL-M02A/`. `preflight-command-index.json` records exact argv, start/end UTC, exit codes and output files for five metadata commands: Docker context show/inspect, selected daemon identity info, container inventory and selected inspect fields. `passive-process-log-index.json` records six commands: one `docker top <target> -eo pid,ppid,comm` and one `docker logs --timestamps --tail 1000 <target>` for each already-running robot, Isaac and GCS container. No follow/automatic retry. Every command had an 8 s subprocess timeout, per-stream output limit 256 KiB for metadata or 512 KiB for process/log capture, and exited 0. Raw stdout/stderr are preserved separately and hash-bound. The three stdout log streams are stored as exact base64 JSON archives (rrm-exact-command-output/v1) to retain CRLF/ANSI/trailing bytes without modifying observations; decode data with base64 and verify the recorded bytes/SHA256. Their cited line numbers refer to decoded original output, not wrapper JSON lines. These limits are observation bounds, not requirements or telemetry tolerances.

`--tail 1000` is a bounded Docker log-entry request; entries may contain embedded newlines, so saved physical line counts can exceed 1000. This is not full startup/mission coverage. The robot tail contains current planner warnings and omits early startup; absence of a guard message here is not proof that none occurred. Isaac/GCS tails retain useful startup statements. Existing log histories were not truncated, cleared or replaced; no restart occurred. Stop at preflight also means no new independent REC-01 flight recorder was deployed or qualified.

All metadata commands ended normally. Observation termination required no SUT action; the 8 s client timeout was configured but not triggered/tested. No runtime emergency stop/cancel/PAUSE/LAND procedure was exercised or declared verified. The future plan must name the permitted observation process, client termination scope and independent runtime/host stop owner without implicitly granting control commands. No simulator stop is authorized here.

## Results
| Area | Gate status | Actual result / limit |
|---|---|---|
| Source/repository identity | PASS | Correct branch/HEAD; prospective source unchanged; conditional designation preserved |
| Host/container/image association | PASS | Local Unix Docker socket; observer/daemon name matches; robot/Isaac/GCS IDs and robot/Isaac image IDs match M01 |
| Executing software association | INCONCLUSIVE | Expected process names present. Five installed executable files hash-match M01. Running `/proc/<pid>/exe`, library maps, effective configuration and source-to-binary association were not inspected after stop |
| Current disarmed/grounded/no motion | BLOCKED | No contemporaneous state/extended-state/truth evidence. No inference from old startup, silent logs or initial spawn pose |
| Exclusive flight/controller authority | INCONCLUSIVE | Command-capable GCS relay exists; no active competition proven, no exclusivity verified |
| Containment and runtime stop | BLOCKED | Privileged shared profile observed; actual allowed target/stop controls and ownership not verified |
| SIL-01 startup/configuration | BLOCKED | Startup history partially preserved; live guard/config/state checks not entered |
| SIL-02 interfaces | BLOCKED | Historical robot_1 topic advertisements and process presence only; no live types, connectivity or authority check |
| SIL-03 clocks/sensors/truth | BLOCKED | Startup sensor/version/vehicle clues retained; no registered current truth/clock/frame evidence |
| Evidence acquisition/integrity | PASS | Bounded passive observations saved with timestamps, exit codes and hashes; not telemetry-admission or system acceptance |
| M01-SF01 issue disposition | PASS | Source finding remains OPEN; independent future end-state method documented, no source change/closure |

The complete gate table is `F00_M02A_GATE_DISPOSITIONS.csv`. No FAIL gate is fabricated from an unknown condition; no PASS is inferred for blocked runtime checks. Each PASS is limited to its stated administrative/observation task.

## Identity and measurement findings
`F00_M02A_SUT_IDENTITY_MANIFEST.json` separates VERIFIED, DIFFERENT and UNVERIFIED associations. Current inspected source files match M01; five installed candidate binaries match their M01 content hashes. This verifies filesystem content continuity, not the executable/library inode actually loaded by a running process. PX4 instance 1, startup script path and MAVLink Onboard 14581→14541 appear in startup logs, but exact firmware version/build/hash and effective parameters remain UNVERIFIED. Isaac application extensions report 5.1.0 at startup; this is not a complete current software bill of materials.

Sensor/frame/ground/clock observations and limitations are in `F00_M02A_CLOCK_TRUTH.md`. M01-SF01 remains in `F00_M02A_VV_ISSUES.csv`; future landing verification is in `F00_M02A_LANDING_VERIFICATION.md`. No protected implementation was changed. All 29 requirement mappings/criteria and the survey exclusion are preserved in `F00_M02A_REQUIREMENTS_MATRIX.csv`; none receives a system acceptance PASS. No new estimator/flight/fault/monitor threshold is introduced.

## Completion and next action
The evidence package and preflight decision are complete; the mission's actual grounded runtime characterization is not. Do not prepare or approve a flight execution request on these observations. Resolve the exact preflight gap using contemporaneous trusted passive state/pose and authority/containment/stop records, or obtain an explicit, tightly bounded read-only preflight-probe authorization that permits acquiring those initial state fields on the now-identified target. Then complete SIL-01/02/03 before reviewing M02B. No generic historical-document recovery campaign or new infrastructure is requested. D-M01-03 remains deferred; no flight command is authorized.
