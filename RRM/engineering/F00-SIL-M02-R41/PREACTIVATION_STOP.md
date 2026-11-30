# M02-R41 — planned-startup admission

Date: **2026-11-30 UTC**. Branch ore_proj, starting commit a97216e4a7b91b020782d99c4571e58aa4016960.

**PREACTIVATION STOP.** No admissible planned-startup and restoration opportunity was established. No matched instrumentation was staged or loaded, no component/workflow was started or stopped, and no capture occurred. R41's matched-capture success criterion is not achieved. The successful R40original-native process and existing MAVROS remain untouched.

This stop follows the directive's Task1condition to stop before activation when prerequisites are unsatisfied, and Task5condition to stop before deployment when safe restoration cannot be guaranteed. It is not a new generic approval requirement or an image-equivalence investigation.

## Available opportunity

Authenticated query confirms airstack-live-replan-ore-proj-one-gpu-5/workspace RUNNING, workflow731047909eaa4a4c97f9d98b432c4248/task9518aac32121470fafc278f26b5ac1fa, matching workspace pod731047909eaa4a4c-9518aac32121470f. Docker metadata was used only after this association.

The bounded authenticated project inventory contains15workflows:1RUNNING,12FAILED_CANCELEDand2FAILED. The separate all-users RUNNING/PENDING/WAITING inventory for the AirStack live-replan family contains only the same running -5workflow. No pre-start/held candidate appears in these inventories. Both result sets are shorter than the50entry request limit; unrelated names or future workflow arrivals were not exhaustively ruled out. See workflow-inventory.csv and inventory-summary.json.

The available running components are:

| Component | Current identity | Original payload |
|---|---|---|
| R40native guard |container28077/host140653/start157275800|Executable5badb2bb...; plugin5173ece...; original config |
| MAVROS |container27734/host133553/start157009300|Executablef9169b41...; original argv/config |
| Isaac/Pegasus |host93582/start155896269|Existing simulation script, unchanged epoch |
| PX4SITL |host94240/start155898464|px4_sitl_default, instance1, unchanged epoch |

The native/MAVROSprocesses were already running before R41; no before-start hook can be applied to them without a new process initialization. Their R40binary/config hashes and absence of matched preload are verified; current original files and selected simulation identities are retained. R41did not repeat a generic safety observation once startup admission failed. R40's25READYsamples/4.789sspan remain historical bounded evidence; current READY, continuous connection/armed/landed state and stationarity are not newly claimed.

## Package and compatibility

Exact archiveSHA256:151ca3e8665d7cba0597d95a6fe3dd698cafc45a9f1c269c6b1992cae599b0b5.

- librrm_matched.so:76eb3c783ed94ceb5eb1fc026b18ba19da290f2331ef9488bca68bda06670a41.
- Diagnostic native plugin:0af97206fb0e03c4226835739dc44d9c17b1ad5ce186bc227dd9d141b23022d3.
- Original native plugin:5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b.

Archive and all internal checksums pass in memory; relevant pinned SDK/header/library hashes match the current target. No archive extraction, DSOload, installation, binary rebuild, new operational snapshot or runtime configuration edit was needed. Existing R37offline qualification remains unchanged; checksum compatibility is not live qualification.

## Two missing lifecycle conditions

**1. Before-start opportunity.** The exact R37server instrumentation is selected with LD_PRELOAD at process initialization; native diagnostics are selected through the candidate plugin/Client instantiation. The reviewed package provides no supported in-place attach. Starting a competing MAVROS or replacing the current instance would violate R41and risk the R40baseline. R41does not itself name a new pre-start instance or authorize workflow creation/restart under an implied lifecycle approval.

Existing startup templates and earlier M04Bproposals are technical artifacts, not evidence of a currently released opportunity. Their example release explicitly remains unverified/authorize_execution=false. R41's current conditional authority is acknowledged; that historical file is not imposed as a new mandatory release format. The missing facts are an actual admissible target/startup mechanism and lifecycle, not another permission to perform the same already conditionally authorized capture.

**2. Restoration compatible with the MAVROS prohibition.** R37's reviewed restoration procedure stops diagnostic native and MAVROS, then starts the originals. R39corrects pending-exit bookkeeping/order but does not remove that MAVROSstop or make it complete safely within3s. No alternative approved restoration/normal-completion route was supplied for a proposed startup target. Merely locating another workflow would not close this independent gate.

The bounded journal stops recording after its window; this does not demonstrate removal of LD_PRELOADor restoration of an original process environment. The library remains mapped until process exit, and the diagnostic native plugin is not the original5173ece...payload. Ending recording, restoring files that were never overwritten, or declaring a surviving diagnostic process restored cannot substitute for the required restoration verification. No approved self-unload or in-place component replacement method is established. These are limitations of the reviewed procedure, not a proof that every conceivable isolated planned lifecycle is unsafe.

## Unperformed capture/restoration

Activation record: **NOT_PERFORMED**. Matched request count0; native/server journals and per-request dataset absent. Timeout count and latency distribution are **not applicable**, rather than a measured zero-timeout healthy episode. R34's historical250mstimeout mechanism is unresolved; neither reproduction nor non-reproduction was tested here.

No startup, signal, replacement, parameter write/repair, reset, deadline/guard/monitor change, fault stimulus, PhysXrecording, flight, actuation or workflow lifecycle operation occurred. No restoration was needed because no operational change was made. Metadata confirms the existing R40native/MAVROSand simulator/PX4epochs are preserved. No future-health guarantee follows from process identity alone.

Safety samplers, journal validation and corrected ordered recovery remain available as previously qualified capabilities; no fresh capture admission, safety watch or clock window was asserted on an unspecified target. Passive metadata inspections introduced no stationarity-dependent measurement or new stationarity prerequisite.

## One next action

**Bind the existing R41conditional capture authority to one concrete approved pre-start simulation lifecycle, including its post-trial restoration/normal-completion disposition.** Supply the workflow/task or other already approved startup target, submitted specification/image identity, the point where exact R37instrumentation can be selected before affected processes start, and the reviewed way original components are verified afterward while preserving current R40MAVROS/native. Explicitly release any otherwise-unapproved provisioning or teardown actions; do not treat this report or a template as authority to perform them.

Then reassess only the unmet lifecycle gates plus fresh lightweight safety/identity admission, and execute the existing bounded package if the conditions are met. No new instrumentation implementation milestone is justified by this stop. Do not repeat R38, signal/replace current MAVROS, reset the recovered native, invent a longer deadline or claim tracing became absent when its window ended.

The29original requirement mappings/criteria and prior evidence columns, M01-SF01and historical evidence remain intact.0PASS/0FAIL/28INCOMPLETE-BLOCKED/1exclusion. The unrelated roadmap edit remains byte-identical and unstaged. No push.
