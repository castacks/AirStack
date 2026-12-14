# T75D | Simulator release and T76 launch readiness

**BLOCKED** · 14 December 2026 UTC · [Workflow 372](https://airlab-share-01.andrew.cmu.edu/workflows/airstack-dev-372)

## Simulator release

The PD authorized the scoped shutdown in response to the release question. The workspace matched OSMO workflow UUID `cceca84f4f1b49468db9916bef230210`. The local Docker cgroup identified Kit and its PX4 child. PX4 reported disarmed and landed, zero armed and takeoff timestamps, and loss of the GCS connection. The last vehicle-command topic timestamp was from startup and had no external flag. No established external TCP client on livestream or GCS ports and no attached Isaac tmux client were observed. The GCS bridge and DDS router remained live.

Following the [G5 lifecycle](../tide-gpu-qualification/T69_G5_LIFECYCLE.md), a qualified pyulog invocation first parsed the bundled PX4 sample. PX4 instance 1 then closed `16_40_24.ulg` at **2,054,341,195 bytes** and released the logger descriptor. The file size and mtime stayed stable across the copy. Pyulog parsed **2:10:17** with zero dropouts. Local source, copied file and independent streamed Box read-back matched [SHA-256](SHA256SUMS). [Box release archive](https://app.box.com/folder/447242132813)

One Ctrl-C went to the identified Isaac tmux pane at 18:46:31 UTC. The pane returned to the shell and Kit exited. The PX4 child was reparented to container PID 1 and remained live after the initial check. The PD separately authorized graceful shutdown of instance 1. A second check confirmed the same container, inner PID 992, PX4 instance lock, disarmed and landed state, no active external control evidence and the stable archived log. The scoped client command was `px4-shutdown --instance 1` from the verified instance working directory inside the simulator container. It returned 255 on server disconnect. The PX4 console printed `Exiting NOW.` and its process remained only as a defunct entry with no open descriptors. No retry or force signal was issued. The workspace, Isaac container, GCS and robot container identities and Docker restart counts matched the pre-stop values.

## Allocation

| Gate | Observation |
|---|---|
| GPU occupancy | Seven samples from 18:50:46 to 18:51:47 UTC, after both exits, showed 0% utilization and no GPU consumers. All reported 48,401 / 48,935 MiB free on `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`. Neither service restarted. [Post-PX4 sample log](gpu-after-px4.txt) · [Post-Kit sample log](gpu-observations.txt) |
| Scheduler exclusivity | Pod GET again returned HTTP 403. OSMO confirms one rtxpro5000 requested, while physical UUID binding and scheduler exclusivity remain unverified. |
| Cgroup RAM | At 18:52 UTC, 47,444,041,728 of 51,539,607,552 bytes charged, giving 4,095,565,824 bytes of strict headroom. Inactive file cache was 41,915,809,792 bytes. There were 142 limit hits and zero OOM or OOM-kill events. Strict headroom was only about 191 MB above the T75B parent peak RSS. Recheck before release. |
| Runtime | Workflow RUNNING at 18:51:36 UTC with 21 h 39 min remaining. Nominal deadline 15 December 16:30:42 UTC. |
| Scratch and Box | Reused T75C's physical 110 GB temporary reservation evidence. Current Box free capacity was 674,734,526,903 bytes. Saved the ULog and verified the guard probe's two committed objects and manifest. Production-count transfer and launch-time reservation remain open. |

## Wrapper guards

[Guard implementation](guards.py) · [Native solver adapter](native.py) · [Frozen T75A publication binding](publication.py)

The protocol module verifies the T75 protocol, design, exporter and publisher archive/member hashes, rejects source files outside the archive roster, and checks SHA-256-pinned execution and archive indexes for seed reuse. Two synthetic index receipts exercised the success, digest mismatch and seed collision paths. The real comprehensive index receipts remain outstanding.

The native guard checks consecutive timesteps and cadence, the t=60 spin-up screen and frozen reference, the 1,201 first crossings and seven checkpoint seals, per-step and output resolution, finite diagnostics and divergence. It stops on missing records or invalid budgets, extrapolates at the 10-turnover checkpoints, and evaluates fixed-window stationarity, balance and the sampling-spectrum A2/A4 at completion. The adapter supplies the measured physics diagnostics and independent D1–D4 and checkpoint witness verdict.

The resource and archive helpers enforce scheduler and memory entry checks, private physical scratch reservation, measured archive and time budgets, immutable upload, independent SHA-256 read-back and recoverable failure receipts. Scratch testing released the reservation. The publication binding seals steps, frames and checkpoints from adapter state using the pinned T75A export primitives. The integration test exercised recorded T75B fields, and the full 1,201-target clock regression used synthetic data. A stubbed integration step checked the live adapter’s Strang call order and t=60 reference. Nine tests passed, including corrupted read-back injection followed by successful retry, under-resolution, missing seals, seed collision, resource failure and safe abort. A separate live Box probe read back both files and their manifest. No new solver steps were taken.

The guard layer, native adapter and publication binding are implemented. Production entry still needs an end-to-end release harness with independent numerical witness binding, device-specific bounded qualification of the integrated path, a seed nonuse manifest from the actual execution and archive indexes, and production-count transfer measurements. The new modules expose no production launch command. [Frozen T75 protocol](../tide-t75/PROTOCOL.md)

```bash
cd ore-ms/ore-ms-research/physics-sil/tide-t75d
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=/tmp/t75b/lib python3 -m unittest -v test_guards test_publication
```
