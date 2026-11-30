# Static Isaac R4 sealed geometry capture

```yaml
milestone: M11
phase: IV
iteration: R4
task_ids: [INT-17]
starting_commit: 0489d4543ff45f1e15544004b7d5c368f093ca3e
result: PASS
live_result: INCONCLUSIVE
```

30 November 2026 UTC. The capture-side producer passed offline. A synthetic run exercised the acquisition, wrote a complete sealed bundle, and passed the existing offline verifier and frozen receipt. Live receipt qualification remains open. [Machine-readable qualification](static-isaac-geometry-r4/sealed-geometry-capture-qualification.json)

## Capture path

- The R4 entry point accepts `--sealed-lock PATH --lock-sha256 DIGEST`. It checks the frozen Isaac lock and the active fixture, stage and exporter pins before starting the app. The existing camera setup verifies the authored pose and effective intrinsics. The R3 acquisition loop obtains the 5 m and 15 m controls, checks them against the lock, and restores the surveyed 10 m target before the timed run. [R4 exporter](static-isaac-geometry-r4/capture_r4.py) · [Frozen lock and receipt](STATIC_ISAAC_GEOMETRY_RECEIPT_R1.md)
- The sealed producer runs the existing 30-bracket clock protocol. At ticks 10 and 30 it takes one writer pair from that bracket's zero-delta render. Both writer deliveries must be inside the bracket, share a fresh native reference, and resolve to the same native simulation time as the witnessed step. The camera and target are sampled at that native time. The raw arrays, survey, R3 frame seal, and both writer receipt times are retained. [Cadence protocol](STATIC_ISAAC_CLOCK_CADENCE_R4.md) · [Sealed producer](static-isaac-geometry-r4/capture_sealed_r4.py)
- After independent replay of the sealed clock journals, the producer publishes each retained pose at its accepted ROS epoch and queries TF at that exact stamp. A separate ROS node handles TF so it can wait without spinning the clock subscriber. Physics counters and time must remain fixed during lookup. The producer records the published transform, request, and response, and creates `endpoint-bindings.json`, the frozen receipt, and the evidence manifest. It publishes the final manifest after the offline verifier admits the bundle. [Sealed verifier](static-isaac-geometry-r4/clock_geometry_r4.py)

A future authorized run should preserve the research package's relative directory layout in the input mount and supply an independently pinned lock and its inputs. The staged exporter is `/capture-input/static-isaac-geometry-r4/capture_r4.py`. Its Python import path needs the sibling `static-isaac-recorder-r2` and `static-isaac-annotator-r3` directories, and the sealed verifier loads the sibling frozen receipt and M08 packages. Its worker result attests acquisition admission before shutdown. Live review still needs the original stage and writer provenance, the host's clean exit evidence, and a trusted manifest digest. The live dependency is whether the pinned Replicator runtime actually delivers both fresh writer packets during a single zero-delta endpoint render and whether the native resolver, exact ROS cadence, and TF lookup all meet the existing gates. CPU fixtures exercise these interfaces through test doubles.

## Offline checks

Seven producer-to-verifier tests covered valid acquisition, stale or conflicting writer references, pre-bracket delivery, incorrect native time, missing TF, inconsistent survey, incomplete journals, corrupted manifest or worker seals, and the historical `100_000_002 ns` interval. The interval replay stopped on tick 11 with no TF and no admitted manifest. A valid target-only depth perturbation changed the receipt hash while preserving the issue binding and its hash. All 124 applicable CPU tests passed. Frozen M05–M08 package and experiment-plan checks passed, and the analytic adapter replay matched the retained qualification byte-for-byte. [Producer tests](static-isaac-geometry-r4/test_capture_sealed.py) · [Analytic M08 qualification](OFFLINE_GEOMETRY_M08_ADAPTER_R1.md)
