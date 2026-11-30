# Static Isaac R4 live clock cadence

```yaml
milestone: M11
phase: IV
iteration: R4
task_ids: [INT-17]
starting_commit: c78b2677f70290e91dd5315d7146f5154dd7b4f8
result: INCONCLUSIVE
```

30 November 2026 UTC. Local Docker inspection of the exact pinned image digest returned exit code 1 with `No such image`. The expected image configuration ID could therefore not be verified. Preflight stopped at that prerequisite, before the GPU, scratch mounts, ROS discovery isolation, and launcher checks for this attempt. [Machine-readable preflight evidence](static-isaac-geometry-r4/clock-cadence-live-qualification.json)

There were zero launches and zero measured epochs. No scientific gate ran, so neither the 20 exact 100 ms intervals nor the exact two-second endpoint difference was evaluated. No acquisition hashes, shutdown journal, or host exit record were produced. The machine-readable result hashes the checked-in worker and offline qualification used as inputs. [Offline qualification](STATIC_ISAAC_CLOCK_CADENCE_R4.md)
