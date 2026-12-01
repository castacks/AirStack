# Static Isaac R4 owner-identity retry

```yaml
milestone: M11
phase: IV
iteration: R4
task_ids: [INT-17]
starting_commit: 76fae1dad61f8a2059848ab30d3e2cbfaa1d8eb0
result: INCONCLUSIVE
```

1 December 2026 UTC. The one authorized AirStack start ran the bootstrap as UID/GID `1234:1234`, with only group `1234`, zero effective capabilities and `NoNewPrivs=1`. The previous OCI execution error did not recur. The bootstrap exited with status 1 before its containment completion marker and before invoking Isaac. Its staged version logged no failed predicate. The exact failing check and in-container GPU access remain unverified. No native writer, clock, or geometry observations were made. [Machine-readable result](static-isaac-geometry-r4/native-writer-owner-qualification.json)

Before startup, stopped-container inspection verified the pinned Linux/amd64 image and config ID, no network or published ports, private IPC, a single assigned NVIDIA device request, no physical flight-controller devices, and the same two scratch binds. Archive metadata showed the launcher and required image directories were traversable by UID 1234. The fixture bind was root-owned with directory mode `0555` and fixture mode `0444`; the output bind was owned by `1234:1234` with mode `0750`. The bootstrap used the image-owned home and the container's private `/tmp` for scratch. The input manifest reverified after exit. Thirty-five targeted CPU tests and frozen M05–M08 integrity checks passed. [Owner overlay](../../overrides/ore-ms-m11-writer.compose.yaml) · [Bootstrap](static-isaac-geometry-r4/run-writer.sh)

The exited container was removed after inspection and the other-container inventory matched before and after. Evidence is under `/root/ore-ms-artifacts/native-writer-owner-r4.vW0OmAWX`. Manifest SHA-256 is `d2bedea4458fbf6f6589cadc06badd2ef8a4773257fe648290bbcdfe7f579e02`. The committed bootstrap includes a failure trap added after the attempt and tested offline. A separately authorized run can use it to identify the rejected predicate before deciding whether Isaac is ready. No capability or mount relaxation follows from this result.
