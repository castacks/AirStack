# T74-DASH infrastructure and preservation receipts

## Read-only runtime observation · 13 December 2026 UTC

| Check | Observation | Evidence boundary |
|---|---|---|
| OSMO workflow | `airstack-dev-370`, UUID `e5f8122f472249898990b3c78687e713`, pool `airstack`, single `workspace` task reported RUNNING. The query's pod name matched the Kubernetes service-account pod claim and workspace hostname. | OSMO workflow list and verbose JSON query. |
| Submitted resources | 10 CPUs, one `rtxpro5000` GPU, 48 GiB memory and 500 GiB storage. These fields and the one-day execution timeout matched the previous `airstack-dev-368` specification. | OSMO workflow spec for both IDs. Workspace GPU visibility was checked independently. Kubernetes denied the pod GET with HTTP 403, leaving scheduler UUID binding unverified. |
| Scheduled execution deadline | Start `2026-12-13T17:56:52.115032Z` plus `86400` seconds gives `2026-12-14T17:56:52.115032Z`. | Derived from the OSMO query and spec. The observed running workflow had no recorded end time. Earlier termination is possible. |
| GPU and contention | At 18:27–18:29 UTC, one NVIDIA RTX PRO 5000 Blackwell was visible, UUID `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`. NVIDIA reported 2,600 / 48,935 MiB in use, 3–4% utilization and Kit PID 3725 as the sole visible consumer. Compute and graphics rows shared the same PID. | `nvidia-smi` and Docker process inventory. Other tasks and future contention are outside the observation. |
| Isaac and PX4 | `isaac-sim-livestream` running since `2026-12-13T18:05:48Z` with restart count zero, Kit PID 3725 and PX4 PID 31723. Robot desktop and GCS containers were running. | Docker state and process inventory. Fresh frames, functional ROS/DDS delivery and client playback were not exercised. |

The observations use OSMO CLI `workflow query` and `workflow spec`, `nvidia-smi`, and Docker `ps`, `inspect` and `top`. The table retains the relevant fields from those responses. The [OSMO workflow record](https://airlab-share-01.andrew.cmu.edu/workflows/airstack-dev-370) requires the normal service access.

## Separate evidence-preservation check · 13 December 2026 UTC

- Read back the T69 and T71 Box checksum indexes and matched their SHA-256 values against the dated evidence. T69 was `446003724e9e2e79a138ec287d19bb93c89d831435e970325fd615fef56499a8`. T71 was `d2bfd03b29dc4d917a9f73604778021275529bc194e6a80b6c85d336431f981e`. The historical member-by-member checks are documented in the [T70 diagnosis](../physics-sil/tide-diagnosis/README.md) and [T71 verification](../physics-sil/tide-t71/README.md).
- Read back the three T70 diagnostic files and matched their SHA-256 values to the separate Box `T70-SHA256SUMS` index. Listed the T71 verification receipts.
- Observed an open PX4 ULog descriptor in the replacement workflow. The recording remains in progress and its durable preservation has not been verified. Preserve any authorized live copy as a provisional snapshot. Use the project's [lifecycle evidence procedure](../physics-sil/tide-gpu-qualification/T69_G5_LIFECYCLE.md) for any separately authorized finalization. No logger, workflow or simulator state was changed during T74-DASH.
- Checked dashboard freshness against the T73 evidence and the replacement-workflow snapshot. Recheck workflow identity, deadline and any new evidence before relying on this snapshot near expiration.

## T74 evidence and workspace check · 14 December 2026 UTC

At 00:10 UTC, OSMO reported `airstack-dev-370` and its workspace task
running. Docker listed `isaac-sim-livestream` up. The previously documented
execution deadline is 17:56:52 UTC on 14 December. The T74 input is the existing
T71 Box archive. Its index, native ledger and all 182 analyzed frames matched
their recorded SHA-256 values. The T74 numerical receipt and plot are tracked
in the repository. The live PX4 ULog preservation status remains unresolved.

## T75 resource and preservation check · 14 December 2026 UTC

At 03:16:48 UTC, the OSMO record showed `airstack-dev-370` RUNNING with
start 17:56:52.115032 UTC on 13 December and an 86,400 s timeout. The scheduled
deadline remained 17:56:52 UTC on 14 December. NVIDIA reported 45,803 MiB
free on the visible RTX PRO 5000 and Kit using 2,564 MiB on that GPU. The
repeated Kit row used the same PID. Docker listed the Isaac container up.
Backing scratch showed 4,105,290,563,584 bytes available and Box reported
697,612,921,442 free bytes. Neither number is a reservation. The workflow
had less than the T76 15 h admission window and no reserved exclusive GPU.
The Box T71 terminal checkpoint and checksum index matched their historical
SHA-256 values on read-back. The active PX4 ULog preservation status remains
unresolved. [T75 protocol and resource decision](../physics-sil/tide-t75/README.md)

## T75A release readiness · 14 December 2026 UTC

At 03:38:27 UTC the CLI reported `airstack-dev-370` RUNNING with the
scheduled deadline 17:56:52 UTC, about 14 h 18 min later. Docker listed
Isaac running. NVIDIA observed Kit using 2,564 MiB on the visible GPU.
Scratch and Box showed 4,097,317,478,400 and 697,612,921,442 free bytes,
respectively. A temporary 110 GB private allocation succeeded and was
released. The active recording was left undisturbed. The PX4 ULog still
requires an authorized preservation check and verified durable copy.
[T75A readiness decision and receipt](../physics-sil/tide-t75a/README.md)

## OSMO 370 expiration preservation · 14 December 2026 UTC

The active PX4 ULog was copied without stopping the logger. The bounded
prefix and contiguous extension passed independent Box SHA-256 read-back.
This verified snapshot remains provisional while the logger writes.
T75A raw fixtures and T74–T75A tracked evidence now have a verified Box copy.
The current receipt records the exact cutoff, operating state, deadline,
archived checksums and outstanding logger finalization.
[Preservation receipt](PRESERVATION_20261214.md)
