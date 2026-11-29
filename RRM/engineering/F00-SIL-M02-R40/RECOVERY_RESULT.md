# M02-R40 — original-native recovery result

**RECOVERY SUCCESSFUL within the bounded observation.** One original-native stop/start completed using the R39ordered-recovery coordinator and unchanged original-only helper. Original native startup logged VERIFIED and reported25READYstatus callbacks. Existing MAVROS was never signaled, restarted, replaced or instrumented.

This is a **new startup episode**, not recovery of a historical latch. Old native27654/host133203/start157002977ended with its historical STARTUP_DEADLINE. New original native28077/host140653/start157275800started through the normal original executable/config/environment and performed its original safe initialization. No guard reset, manual parameter write or safety-logic change occurred.

## Prerequisites and exact selection

Authenticated OSMO workflow/workspace/pod association again passed for airstack-live-replan-ore-proj-one-gpu-5/workspace, pod731047909eaa4a4c-9518aac32121470f. The selected robot is94640be7feed...; intended PX4SITLinstance1/host94240/start155898464is the unchanged child of simulator93582/start155896269. The FCU remains internalUDP172.31.0.200:14581with empty GCSURL, system2. Simulator source fingerprints match the recorded R20chain; truth-output environment remains empty. There was no recorder activation, flight state observed or actuation command. Task silence is not treated as absence of authority; any received active/pending goal would stop the observer.

Initial current telemetry was connected/disarmed/ON_GROUND, monitorhealthy/no timeout/escalation and nativefalse/STARTUP_DEADLINE. The initial short1sgraph observation did not discover the parameter service within250ms. A bounded3sexact-node discovery then observed the expected GetParameters service and returned thrust_scaling type3/double1.0in101.196ms. This establishes later availability/validity; it does not prove the service was absent during the initial short graph snapshot. No operational recovery occurred until this prerequisite was established. The native250msdeadline was unchanged.

A fresh0600snapshot and original executable/plugin backups were prepared under a private0700/tmpdirectory. Only the unchanged component.py helper was copied to a helper-only prefix; **no diagnostic DSO/plugin was deployed or selected**. Original helper SHA256918a878f36edf02e9ce148e6b469efe2d6caac97a574abab45746ea41c0ab3c9and R39coordinatorbca5f78a...were verified. The driver only permits native startup; passing the server role to its launcher fails closed. MAVROS identity/config/environment must remain unchanged throughout.

## Controlled execution

- One SIGINT to the exact old native identity, with the unchanged3sprocess-exit limit. Stop-attempt entry to successful helper result was0.244224s; no escalation, repeated signal or delayed recovery was needed.
- Native exit was confirmed before startup. Fresh post-exit MAVROS/ground/monitor messages were required while MAVROS stayed running. The R39coordinator authorized one original-native start after those server observations; its server start count remained0.
- New native mapped only the original installed plugin and exact original environment/config. No candidate prefix/preload or diagnostic flags were in the native runtime environment. The original initializer's normal Set/Get behavior is unchanged; thrust_scaling was already1.0and is observed1.0afterward. No external Set/repair client was created.
- A configured8spost-mapping observation measured8.013471sincluding polling overhead. The raw observer ended normally by an owned stop file, exit0; no cleanup signal was sent to MAVROS or the original native.

`runtime/recovery-record.json` and `recovery-timeline.csv` preserve wall/monotonic timestamps, helper results, exact argv and identity checks. Wrapper exit0is not the sole result: the bounded completion event, failure=null, original mapping verification, raw callbacks and cleanup status all agree.

## Results and limits

| Measurement | Actual evidence |
|---|---|
| Original native startup | INFO PX4 actuation startup: VERIFIED in runtime/native-restored.log |
| Startup status after mapping |14WAITING_FOR_SAFE_STARTUP callbacks, then25READYcallbacks |
| Readiness Boolean |14false during normal waiting, then25true; no received false after the first READYstatus |
| First READYreceipt |3.207781safter mapping verification |
| Observed READYstatus sample span |4.788712sacross25callbacks |
| Full post-mapping sample count |248callbacks across all8required channels |
| Complete concurrent observer |327callbacks/11.430282s,0critical records, clean final summary/exit |
| MAVROS state during post window |7received connection-state messages: connected/disarmed;35extended-state messages:ON_GROUND |
| Monitor during post window |32messages per monitor channel: healthy, timeout/escalation=false, intervention inactive/deadline=false |
| MAVROS process identity |92sampled checks with same container27734/host133553/start157009300and environment hash; original binary/config unchanged before/after |
| Post-recovery external readback |type3/double1.0, completion109.989mswithin the250msrequest budget |
| Native readback proof scope |Own VERIFIED/READYstate under original validation predicates; per-request native timing is not instrumented |

These are **received samples within the recorded interval**, not continuous or lossless readiness claims. The first3.208spost-mapping were initialization waiting; the entire8swindow must not be described as READY. No native READBACK_UNVERIFIED, STARTUP_NOT_VERIFIED or other terminal startup status was received in this window. Historical R20/R30/R34/R38latches/failures are not relabeled as recovered, and historical timeout cause remains unresolved.

READYdoes not exercise a control-service admission call. No flight/control request was issued to test admit(). Actual command admission and measurements requiring independent stationarity remain separately gated. ON_GROUNDdoes not establish physical stationarity. Callback publisher GID was unavailable in this installed rclpy metadata; raw middleware timestamps and targeted endpoint GIDs are preserved without inventing per-callback PID attribution or cross-clock latency. Source identity is supported by verified unique processes, mapped binaries, target namespace and endpoint metadata. The later exact-topic metadata probe found one publisher/type/GID per selected channel; native readiness/status and MAVROSstate node-name labels were _NODE_NAME_UNKNOWN_, while monitor ownership was named. These unavailable labels are preserved, not filled from a guessed GUID/PID mapping. Producer-level zero message loss is not established.

## Binary/configuration and MAVROS continuity

| Component | Preserved identity |
|---|---|
| Original native executable |5badb2bb1c660e64012d88e09f695181e8ec7132fee91b9bdd9e85a7d34e52ab |
| Original native plugin |5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b |
| Native launch parameter file |8b6c16fbc6c8b8fca6bc1459144a9c02acc46dc75710c0f405943ed0119d3082 |
| Existing MAVROS executable |f9169b41f3759561205ca3443f9defbe5ee55203cc2e2aa71968e4f3e5c52c94 |
| Existing MAVROS process |container27734/host133553/start157009300, unchanged |

All existing MAVROSparameter-file hashes, original argv and environment matched before/after. All native parameter/DDS profile fingerprints and original runtime environment were retained. The startup timeout remains10s; that configured guard limit is not asserted to be an original F00acceptance threshold. Simulator and PX4identities remained unchanged. No unexpected process transition was observed beyond the authorized native replacement. See original-identities.json, final-original-integrity.json and final-host-processes.stdout.txt.

The private snapshot/backup remains inside robot/tmp/rrm-r40-original-recovery-20261129/private, outside Git. Owned observer exit/absence is verified. Its327raw callbacks and final count agree. The session output directory was renamed to host/tmp/rrm-r40-runtime-output-20261129so the new original native's existing log inode stays open outside the checkout. No process was restarted for cleanup.

## Verification progress and next executable activity

The original guard is supported as READYfor the observed sample span, and the deployment supports proceeding to separately scoped passive verification subject to a **fresh** admission check immediately beforehand. Independent PhysXtruth/stationarity is still unqualified; R40does not admit a stationarity-dependent measurement, matched deployment, recorder activation or controlled flight.

One recommended next action: **arrange the exact R37matched package for the next already planned, separately authorized MAVROS/native initialization opportunity**, with the lightweight preflight and R39corrected recovery ordering. Load server hooks at initial process creation, preserve original control/safety behavior and verify safe server state before the native step. Do not stop this healthy MAVROS solely to reproduce R38, attempt unsupported in-place attach, change deadlines or relax monitor stops. Any revised startup/capture-anchor sequence needs explicit PD review before execution; R40authorizes none of it. See R39ACTIVATION_REVIEW.md for the supported mechanism and remaining startup-opportunity dependency.

All29requirement mappings and prior acceptance/history columns, M01-SF01and historical evidence remain preserved. Original verdict count remains0PASS/0FAIL/28INCOMPLETE-BLOCKED/1exclusion. Grounded/disarmed samples support the necessary state subclaim of MAP-006/011but not their required landing/task episode. Native/MAVROSfingerprints support a configuration subclaim for MAP-023but not full frozen-kit equivalence. Observer exit0and327callbacks are not full REC-01/zero-loss acceptance evidence. The configured10sguard deadline is not promoted to an original startup criterion.

No Git push. No MAVROSshutdown/restart, manual parameter write, guard reset, matched instrumentation, PhysXactivation, flight command, fault injection or physical actuation. The unrelated roadmap edit remains byte-identical and unstaged.
