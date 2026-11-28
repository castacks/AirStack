# M03 startup chronology and root-cause assessment
2026-11-28 UTC; source baseline98a397453daa04e8dd71bbcd96bbd84268423d4d; ore_proj. Offline retained-file/source investigation only. **Historical mechanism: dependency-ordering/window miss followed by intended fail-closed latch. Current M02 failure matches that terminal state, but its original transition chronology is not retained.** No new startup trial or runtime query.

## Two distinct episodes
Exact event inventory with source locators/clock domains: `RRM/evidence/F00-STARTUP-M03/M03_STARTUP_TIMELINE.csv`. Decimal recomputation: `M03_TIMELINE_RECOMPUTATION.json`. These are independently rebuilt from retained primary records, not copied summary numbers.

| Episode / event | Retained observation | Interpretation / limit |
|---|---|---|
| E1,2026-11-27: interface/MAVROS launch | Docker reports18:43:10.818346916 /18:43:10.818344703UTC | Process-launch reports, not measured guard-construction origin |
| E1: guard error | Producer1795805000.934741647; Docker receipt18:43:20.937541747UTC | STARTUP_DEADLINE logged; native steady origin uninstrumented. Do not subtract10s and label it an observed construction time |
| E1: graph/PX4 startup | Graph18:43:23.924567918; PX4 log18:43:32.436192713UTC | Guard failed before actual PX4 process/transport readiness |
| E1: MAVROS first recorded heartbeat | Producer1795805020.210903826; Docker18:43:40.212123920UTC | Producer-log interval after guard error19.276162179s, not packet latency or exact timeout overrun |
| E1: same-boot process ticks | PX4 starts21.62s after interface process | Independent kernel-clock corroboration;100Hz, less than20ms conservative delta quantization. No UTC conversion |
| E2,2026-11-28: container order | Robot starts0.638828004s after Isaac container | Container order does not establish PX4/MAVROS readiness |
| E2: app/graph/PX4 | App complete17:00:41.622809162; graph17:01:43.340225256; PX4 start17:01:46.988224918UTC | App complete→graph61.717416094s; graph→PX4 start3.647999662s. Bounded Docker receipt records, not pure compute/physics latency |
| E2: companion path | Onboard UDP17:01:52.667496977UTC | PX4 log→Onboard5.679272059s; not a recorded first MAVROS callback |
| E2: original guard construction/deadline/first safe pair | MISSING | Robot log tail begins18:03:10, long after startup. No numeric origin, initial timeout readback, callback/service trace or original failure time recovered |
| E2: M02 current probe |19:40:32.897881–19:40:34.956154UTC | Connected/disarmed/ON_GROUND but ready=false/STARTUP_DEADLINE. Later observation does not reconstruct startup. ROS header8810.389803072s is a different domain from guard steady/UTC |

E1 observed timeout was10.0s in retained GetParameters; source default10.0/valid(0,60] remains unchanged. E2 source/configuration is consistent with that default, but actual E2 timeout was not independently queried. Do not transfer E1 values/timing or infer repeatability. Two represented episodes do not supply two independent measured guard-transition trials or a statistical startup budget.

## Source trace and transition chain
`M03_SOURCE_TRACE.csv` pins20 locations/hashes. `interface.launch.py` appends MAVROS and robot_interface Node actions without waiting for connected/safe/provider readiness. Native process loads the MAVROSInterface plugin, which constructs Px4ActuationGuard. Its non-static `started_=steady_clock::now()` member runs before its constructor body. Isaac app-ready/app-complete precede vehicle creation; source creates backends/PX4 on first Play computation.

The guard's200ms wall timer requires fresh receipt-time State/ExtendedState within500ms, connected=true, armed=false, ON_GROUND and no pre-init unsafe latch. Config must be lexical typed double1.0 and valid startup timeout. Before any attempted transaction, unsafe evidence or elapsed steady startup timeout terminally sets attempted=true and retains initialized=false. Otherwise it waits for parameter-service availability, rechecks safety, sets attempted=true **before** Set/Get, and initializes only on successful Set, exactly one finite PARAMETER_DOUBLE1.0 readback and final safe state. Ready requires initialized plus readback age<=500ms; admit rejects uninitialized and revalidates parameters read-only. An armed/in-air pre-init event, invalid config, failed transaction, exception or deadline cannot be cleared by later good messages. Only a previously successful instance may recover fresh readback. No reset service exists.

Steady constructor deadline, ROS simulation/header clock, producer log epoch and Docker receipts are distinct. Query-mutex contention can defer evaluation; service waits/transactions are bounded individually but no hard-real-time whole-transaction10s completion guarantee is implemented. This is a contract/verification limit, not a newly established cause of this missed-dependency failure. The candidate leaves these guard semantics unchanged.

## Hypotheses and confidence
| Hypothesis | Disposition / confidence | Evidence and unresolved distinction |
|---|---|---|
| Timeout expires before dependencies available | CONFIRMED for E1, high confidence within recorded source/binary limits | E1 PX4 process birth after interface by21.62s, error before PX4 startup, heartbeat19.276s later; no counterfactual runtime trial. Consistent but not independently reconstructed for E2 |
| Incorrect initialization/dependency ordering | CONFIRMED source integration gap; strongly supported causal E1 | MAVROS/interface co-launched without readiness barrier; app/container signals are insufficient. Actual deployed outer OSMO entrypoint identity not proved |
| Incorrect time domain | NOT SUPPORTED by available evidence | Guard uses steady clock/wall timer; use_sim_time does not alter its origin. Missing clock traces prevent a blanket proof of all timing correctness |
| Guard state-machine defect causing false readiness failure | NOT ESTABLISHED | Terminal deadline followed by no automatic recovery is intended fail-closed behavior. Offline tests reproduce it without a defect or state reset |
| Configuration mismatch causing this reason | NOT ESTABLISHED as cause | E1 typed double1.0 and valid timeout retained; reason is not CONFIG_REJECTED/STARTUP_NOT_VERIFIED. E2 effective readbacks/source-build association incomplete; cannot rule out every configuration contribution |
| Dominant source of pre-PX4 delay | UNRESOLVED | Scene/asset preparation, scheduling/compute and backend phases not discriminated. Graphics warnings or current load cannot establish cause |

The repository OSMO helper compares container StartedAt to reconcile epochs; both episodes have robot-after-sim container ordering, which is insufficient as an FCU-readiness proxy. This is a source predicate limitation, not proof a particular deployed workflow executed it. Do not modify/cancel OSMO or assign vendor blame from it.

## Engineering conclusion
No native-guard change is justified by the observed terminal behavior. The smallest selected correction addresses the **inner launch dependency gap**: an opt-in, bounded, read-only one-shot gate before native interface construction. Preserve native timeout, unsafe/freshness/typed-transaction/admission and terminal latch. Do not simply increase timeout, retry failed initialization, force readiness or treat a later heartbeat as recovery. The exact proposed four-file patch, tests and approval conditions are in `M03_CORRECTION_PROPOSAL.md`. No protected source was changed or patch applied. Existing failed SUT remains unchanged and M02B flight unauthorized.
