# T75C | T76 launch-readiness receipt

**BLOCKED** on workflow 372 · 14 December 2026 UTC · [T75B baseline](../tide-t75b/README.md)

## Startup and shutdown eligibility

The live OSMO spec for [airstack-dev-372](https://airlab-share-01.andrew.cmu.edu/workflows/airstack-dev-372) still has AUTOLAUNCH and ISAAC_SIM_LIVESTREAM enabled. Its bootstrap patches the pinned image entrypoint to pull and tag a robot image before invoking AirStack. The image entrypoint calls AirStack unconditionally. The livestream Compose command starts Kit in tmux regardless of the standard Isaac service's AUTOLAUNCH check. The W0 no-simulator wrapper was absent from the effective spec. [W0 proposal](../tide-t76-w0/t75b.yaml) · [Compose source](../../../../simulation/isaac-sim/docker/docker-compose.yaml)

The workflow query matched the local pod. The local Docker daemon owns container `d55e7e911a9bab8b540ff23620678d855b4483da548ccc062a11394d2fd83497`. Kit PID 4145 belongs to that container cgroup, and PX4 PID 32596 is its child. Docker restart policy is `no` with zero restarts. The startup path sends the launch command once to tmux pane `isaac:%0` and leaves the container sleeping. No recurring in-container launch supervisor was found. A fresh container start would run its original command again.

No tmux clients were attached. Both ends of the observed local TCP 49100 connection belonged to Kit. WebRTC UDP 49099 is published. Those observations leave external viewer, controller and experiment dependencies unresolved. PX4 has an open, growing ULog under `/tmp/tmpg4li51kf/log/2026-12-14/16_40_24.ulg` inside the container, 1,966,828,781 bytes at 18:40:09 UTC. The owner has yet to confirm session inactivity and release for shutdown. No logger, process, startup file or workflow was changed.

Once the session owner confirms inactivity, safe vehicle state and no dependent users, re-identify the same container and PX4 instance. Follow the [G5 lifecycle procedure](../tide-gpu-qualification/T69_G5_LIFECYCLE.md) to close the logger, verify stable size and closed descriptors, and preserve the parsed ULog with SHA-256 read-back. After rechecking the pane and foreground command, the scoped stop is a single `docker exec isaac-sim-livestream tmux send-keys -t %0 C-c`. It pauses simulator-fed telemetry and streaming while retaining the workspace, tmux and the GCS and robot containers. Verify Kit and PX4 exit, the pane stays idle and the GPU stays unoccupied for at least 60 seconds. Keep the simulator service stopped for the qualification window and keep the workflow running.

## A4 disposition

**Startup observation outside the production acceptance window.** The locked rule uses the post-spin-up sampling-window mean velocity shell spectrum `E_mean.npy`. From it, count strict positive adjacent differences in E(k) across integer shells with kη ≥ 0.5 and k ≤ 85. Use η from the production summary and require **zero** upticks. This detects high-wavenumber energy accumulation associated with under-resolution. The applicable window starts at the first native crossing of t=60 and spans the fixed 60 target turnovers. The five-step T75B fixture ended at t=0.009916945160550628 and recorded **17 upticks**. That value is retained. Production A4 remains unmeasured. [Frozen protocol](../tide-t75/PROTOCOL.md) · [Locked audit implementation](../tide-gpu-qualification/t69-production/science_audit.py) · [Fixture audit](../tide-t75b/audit.json)

## Production prerequisites

| Gate | Observation and decision |
|---|---|
| Workflow and device | RUNNING, UUID `cceca84f4f1b49468db9916bef230210`, pool airstack. Spec requests one rtxpro5000. Visible UUID `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`. Pod API returned HTTP 403. Physical device binding and scheduler exclusivity remain unconfirmed. |
| GPU occupancy | Kit held 2,628 MiB throughout the [seven samples](gpu-observations.txt) over 60 seconds. 45,739 of 48,935 MiB free. No other GPU process was observed. Uncontended interval unavailable. |
| Cgroup RAM | At 18:40:59 UTC, 49,544,310,784 of 51,539,607,552 bytes charged. Strict headroom 1,995,296,768 bytes. Inactive file cache was 43,423,846,400 bytes and may be reclaimable. Zero cgroup OOM events. T75B peak parent RSS was 3,904,667,648 bytes. Available production headroom remains unverified. Reassess after any authorized stop. |
| Scratch | Private test physically reserved 110,000,025,600 bytes and released the allocation. Overlay reported 4.304 TB free. Recheck and reserve at production entry. |
| Archive | Box reported 674,734,526,903 bytes free. The T75B archive still lists 12 run files. A fresh streamed read of step0005.json matched its manifest. T75B verified 15 files, and T75A verified a 26-object transport probe at 44.2 MB/s up and 138.6 MB/s verified read-back. At those earlier rates, a 100 GB round trip projects to 0.83 h before production object-count overhead and retries. Full production transfer guard and quota remain open. |
| Runtime | Start 14 December 16:30:42.422116 UTC. Deadline 15 December 16:30:42.422116 UTC. About 21 h 49 min remained at 18:41 UTC. Latest nominal start for the 15 h threshold is 15 December 01:30:42 UTC. |
| Integrity and guards | All ten T75/T75A hashes match the baseline. Publisher ZIP hash still matches. T75B qualifies the bounded exporter, restart and RNG paths. The older T69 wrapper and bounded T75B harness do not implement the complete frozen T76 launch contract. Full production guard integration and a bound manifest remain open. |

The design input and protocol agree on velocity seed **761513**, OU seed **762521**, scalar seed **763531**, and 256³ FP64 with ν = κ = 0.0024. Tracked research records revealed no earlier run using those seeds. Complete execution and archive index verification is pending.

Freeze the target reference on the native crossing of t=60, subject to the four fixed spin-up blocks in [40,60) and the 1.5–3.0 turnover range. Sample first crossings at `t0 + 0.05 j T_ref` for j=0…1200. Full checkpoints are required at j=0, 200, 400, 600, 800, 1000 and 1200. The wrapper must enforce native timing, frame admission and integrity, resolution and full-state evidence, checkpoint and archive budgets, and preservation on failure. Spin-up is capped at 4 h or 30,000 steps, and the full run at 120,000 steps and 12 h compute plus 2 h read-back and 1 h margin. The frozen protocol remains the authority for stopping and scientific acceptance.
