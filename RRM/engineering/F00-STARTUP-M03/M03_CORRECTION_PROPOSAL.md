# Proposed minimal startup correction
2026-11-28 UTC. **REVIEW CANDIDATE ONLY; not applied, installed, deployed or runtime-validated.** Patch: `M03_PROPOSED_INTERFACE_STARTUP.patch`; exact target/base/proposed hashes: `M03_PATCH_FILES.json`. Four targets, all under interface_bringup: existing launch/CMake/package.xml plus new scripts/wait_for_mavros.py. Guard/PX4/controller source has zero changes.

## Selected behavior
Default `interface_defer_until_mavros_ready=false` preserves legacy launch. PD must explicitly select true and a finite positive `interface_startup_dependency_timeout_s`; no enabled-mode budget is silently supplied.60s appears in synthetic tests only and is not an approved F00 timeout, runtime budget or statistical design. Gate wait is an additional explicitly selected startup phase; no unchanged end-to-end power-on/startup limit is asserted. Any authoritative end-to-end timing allocation must be reviewed before adoption.

Opt-in mode starts MAVROS but withholds the native robot-interface process. One read-only helper observes connected/disarmed State, ON_GROUND and exact typed GetParameters/SetParameters service advertisements in the selected absolute robot/interface namespace. It uses monotonic receipt time, the existing native500ms receipt-freshness basis, one immutable total wait budget and terminal unsafe/type/clock/deadline failures. It creates no control publisher/client, sends no request, changes no parameter and never emits actuation_ready.

Only helper exit0 schedules exactly one native interface process. Event handler is registered first; absolute namespace is pinned for a callback that may execute after its enclosing launch scope unwinds. Duplicate/error/signal exits cannot launch or retry it. Failure logs and leaves the interface unstarted; it does not restart/shut down containers, PX4, other stack processes or the OSMO workflow. This is a one-shot startup dependency barrier, not a new ongoing monitor or controller.

The newly constructed native guard still performs its full fresh-state checks, default10s constructor-origin timing, one typed Set/Get transaction and fail-closed terminal behavior. Service advertisement is not transaction success. Dependency loss or unsafe evidence during handoff is independently rechecked by the guard and may still fail. No old failed instance is reset, and the helper cannot make it ready. The proposal is for an explicitly authorized fresh startup, not hot-attaching a second interface to the running SUT.

## Why this option
| Alternative | Assessment |
|---|---|
| Increase native10s timeout | Not selected. One historical delay does not justify a new threshold or startup distribution; arbitrary delay still fails and guard semantics change |
| Reset latch/retry after heartbeat or force readiness | Rejected. Permits implicit recovery of failed initialization and weakens intended fail-closed behavior |
| Start guard deadline at first connected event | Not selected. Changes native deadline semantics, can hide unbounded dependency wait and needs a new contract |
| Manual controlled startup ordering | Valid possible operational recovery under later authority, but does not encode the missing source dependency. No restart is executed in M03 |
| Opt-in one-shot launch gate | Selected candidate: isolates dependency waiting from unchanged native transaction safety, is bounded explicitly, and is unit-testable without changing flight-control behavior |

## Tested and still unproved
The actual candidate Python policy and proposed launch function pass deterministic offline tests; exact patch applies in an isolated RRM copy and passes read-only git apply --check. Delayed dependency counterfactual at29s starts a new model guard after prerequisites with its original10s interval; the old model remains latched. Native-guard assertions are the existing source-derived Python reference, not a compiled C++ execution.

No ROS executable/package build, actual helper process, namespace/event context, DDS delivery, service availability, source/header freshness, handoff scheduling, native binary/parameter correspondence or runtime startup success is established. The original guard's query/service scheduling limits remain. Early unsafe evidence seen by the helper is terminal; no claim of gap-free whole-host unsafe-history capture is made. The native guard must recheck after process construction. Existing direct MAVROS/control paths still require independent authority assessment.

PD review must approve/amend the opt-in sequencing contract, total dependency budget and exact targeted application/build/fresh-startup scope. Confirm whether original end-to-end startup criteria constrain that extra phase. No need to recover every historical receipt for an explicitly scoped diagnostic validation. The current failed native instance cannot recover through this patch without a new authorized startup. M04 is a proposed non-flight validation plan, not authority to apply/run this candidate.
