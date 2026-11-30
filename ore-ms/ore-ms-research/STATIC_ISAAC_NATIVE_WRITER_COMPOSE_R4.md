# Static Isaac R4 AirStack-managed native writer attempt

```yaml
milestone: M11
phase: IV
iteration: R4
task_ids: [INT-17]
starting_commit: 04ad8270627d46cd00f9b345a58f1406c3bf37f7
result: INCONCLUSIVE
```

30 November 2026 UTC. AirStack selected only `isaac-sim-livestream` in project `ore-ms-m11-writer`. The stopped-container preflight passed. The single start request failed at OCI process initialization with exit 126 and `stat /isaac-sim/python.sh: permission denied`. Docker retained status `created` and a zero start timestamp. Isaac did not start, so there are no sensor packets, native events, ROS epochs, or scientific result. [Machine-readable result](static-isaac-geometry-r4/native-writer-compose-qualification.json)

The approved AirLab image pulled by manifest digest `sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697`. Local inspection confirmed Linux/amd64 and config `sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd`. The staged two-prim USD matched `a6664a3bd426d28a6c958b046901e3b3fd9656909700ad3dfb9bb43e198fd6f7` before and after. The resolved service and stopped container had no dependency services, no network, no published ports or serial devices, private IPC, all capabilities dropped, one assigned NVIDIA GPU request, and exactly the two scratch binds. The worker command bypasses the stock vehicle and livestream startup. The ROS environment is restricted to domain 91 and localhost. In-container GPU access was unobserved. [Diagnostic overlay](../../overrides/ore-ms-m11-writer.compose.yaml) · [Frozen fixture](STATIC_ISAAC_GEOMETRY_RECEIPT_R1.md)

The native writer mode uses the qualified controls to establish the 15 m reference watermark, restores the 10 m target and runs a single explicit-step clock bracket. It retains both raw writer buffers, per-writer references, callback receipt times and direct resolver output. The independent verifier rechecks the witness, counters, reference freshness, native time and actual ROS bytes using the sealed journals. Twenty-five targeted CPU tests passed and the frozen M05–M08 checksums matched. [Native writer recorder and reviewer](static-isaac-geometry-r4/native_writer_r4.py) · [Sealed geometry capture baseline](STATIC_ISAAC_SEALED_GEOMETRY_CAPTURE_R4.md)

Read-only archive inspection found `/isaac-sim` owned by UID/GID `1234:1234` with mode `0750`. The Python launcher itself is mode `0755`. The image selects `root`, the stopped configuration adds no supplementary groups, and the capability drop removes the normal DAC bypass. These observations explain the traversal failure. The next bounded action is to preflight the service as the image directory owner with only the dedicated output bind writable by that identity, keeping the isolation controls. That change and another attempt require a separate authorization.

The failed container was removed after recording its exit state. The before and after Docker inventories matched. The raw evidence is at `/root/ore-ms-artifacts/native-writer-compose-r4.tP7wCCvk`. The evidence manifest SHA-256 is `4cba8720b485cf0642cef67654174d6c058767b5e385e95cdd9f7334a921fbd5`.
