# Static Isaac R4 clock cadence qualification

```yaml
milestone: M11
phase: IV
iteration: R4
task_ids: [INT-17]
starting_commit: 55ab8c9785c8d18905a8ab7648aebab55f2fe718
result: PASS
live_result: INCONCLUSIVE
```

30 November 2026 UTC. The fixed-window worker passed offline qualification. No live Isaac run was part of this revision, so the runtime's ability to produce the required sequence remains unqualified. [Machine-readable results](static-isaac-geometry-r4/clock-cadence-qualification.json)

## Protocol

The explicit worker accepts `--cadence` for the fixed schedule. Nine explicit-step brackets at ticks 1–9 warm up the clock after the existing stage and physics initialization. The next 21 brackets are assigned prospectively to ticks 10–30. These are experiment tick labels. The worker records and verifies the runtime's independent counters at each boundary. Each bracket uses the qualified inert play/commit, one `World.step(render=False)`, synchronous zero-delta render and three-second ROS polling protocol. The existing two-bracket diagnostic remains the default invocation. [Qualified explicit-step protocol](STATIC_ISAAC_EXPLICIT_CLOCK_R4.md) · [Worker](static-isaac-geometry-r4/explicit_clock_r4.py)

A persisted post-step event must fall within the step's host-monotonic boundaries and match the native counter. World and available Simulation Manager counters must agree with that advance, and the native times must stay fixed through render and polling. Both clock graph ports must show the witnessed monotonic simulation time. The bridge's existing truncation maps that time to integer nanoseconds, and the accepted stamp must appear in the actual ROS deliveries. Raw journals keep every delivery, including duplicates and queued copies of the immediately preceding epoch. [Native witness](static-isaac-geometry-r4/physics_witness_r4.py) · [Offline geometry integration](STATIC_ISAAC_CLOCK_GEOMETRY_INTEGRATION_R4.md)

Starting with tick 11, the worker checks each measured stamp difference against exactly `100_000_000 ns` before starting the next bracket. Tick 30 also checks the direct difference from tick 10 against exactly `2_000_000_000 ns`. The first failing gate stops acquisition. An interval failure retains both verified epochs and records the observed and required differences. The worker seals its acquisition journals and configuration by SHA-256 in `cadence-result.json` before native close. An incomplete sequence or missing evidence cannot earn PASS. Future live qualification requires a bounded host launcher and independent review of the sealed evidence, shutdown journal, and host exit. [Frozen fixture](static-isaac-receipt/fixture.json) · [Roadmap mandate](RESEARCH_ROADMAP_MANDATE.md)

## Offline results

- The valid run completed nine warm-up and 21 measurement epochs with 20 exact intervals and an exact two-second endpoint difference. All 89 raw callbacks were retained across warm-up and measurement.
- The synthetic replay using the two historical native times stopped at tick 11 with accepted epochs `400000005` and `500000007 ns`, a difference of `100000002 ns`. These values come from the checked-in historical summary. This exercise verifies rejection at the first interval and does not extend that historical live run to ticks 10–30. [Historical live summary](static-isaac-geometry-r4/explicit-clock-live-verification.json)
- The tests also exercised stale-only delivery, incorrect wire mapping, a missing native witness, a contradictory Manager count, and missing or truncated acquisition journals. The evidence seal binds accepted ROS samples back to the retained raw callback ranges and native time. [Deterministic tests](static-isaac-geometry-r4/test_clock_cadence.py)

All 109 applicable CPU tests passed, including five new cadence tests and seven frozen receipt tests. The frozen M05–M08 package and experiment-plan checksums passed. The historical readiness results remain in Git at the starting commit.
