# T75F | Memory-pressure release receipt

**A. READY FOR PD RELEASE REVIEW** · 14 December 2026 UTC · [T75E baseline](../tide-t75e/README.md)

The memory gate passed in one integrated CUDA repeat after releasing clean cached pages from 35 unique tensor artifacts produced by earlier bounded runs. Linux `POSIX_FADV_DONTNEED` targeted those private files. Their contents, the frozen protocol, the solver, the publication code and the 1% PSI guard remain intact.

## Diagnosis and correction

The 41.95% T75E trace showed stalls both while dirty bytes were near zero and while about 1 GB was dirty. In T75F, the 12-second idle phase showed zero cgroup full-memory stalls and approximately 280,000 scanned pages. CUDA setup added 104 ms of full-memory stalls. One compute-only step added 0.1 ms. Publishing the checkpoint raised dirty cache to 947 MB. Its 0.74 s fsync added 468 ms of full I/O pressure and zero full-memory stall time. The independent old full-grid witness also added zero full-memory stalls when run against the sealed diagnostic checkpoint.

Host full-memory PSI avg10 peaked at 30.08% during the diagnostic, and the cgroup recorded 486,528 direct page scans with zero limit events. Reclaim was active below the cgroup limit and outside checkpoint publication. This supports shared reclaim pressure on file cache as a contributor. T75E did not capture host-pressure or reclaim counters, so the exact cause of every historical stall remains unresolved. The targeted correction released **10.94 GB** of cached pages by file residency measurement. The cgroup charge fell from **34.17 GB to 22.95 GB** across the advisory call. [Phase and memory telemetry](telemetry.json) · [Scoped advisory utility](private_cache.py)

## Single qualification repeat

| Measurement | T75E isolated baseline | T75F after cache release |
|---|---:|---:|
| Peak cgroup full PSI avg10 | 41.95% | **0.18%** |
| Accumulated full-memory stalls | 8.245 s | **0.025 s** |
| Peak cgroup charge | 41.29 GB | 27.52 GB |
| Inactive file cache at peak charge | 34.81 GB | 19.43 GB |
| Peak anonymous memory | 3.34 GB | 3.38 GB |
| OOM events / OOM kills | 0 / 0 | 0 / 0 |

The 41.29-second monitored window included pre-run idle and post-run settling. All 275 samples were at or below the unchanged 1% threshold. The repeat had zero limit events and at least **24.02 GB** of raw cgroup headroom under the 51.54 GB limit. Peak charge excluding inactive file cache was **8.08 GB**. Those measurements support the bounded working set and the live pressure guard remains necessary at release.

Five 256³ FP64 steps admitted three frames and reproduced ten committed files after injected abort and checkpoint restore. Native timestamps, independent numerical witnesses and balance errors exactly matched the T75E isolated receipt. [Repeat receipt](repeat.json)

## Release gate

Workflow 372 was RUNNING at **19:21:02 UTC** with **21 h 09 min 40 s** remaining versus the frozen 15-hour minimum. Its observed device, `GPU-17194e29-090d-757c-9af0-2b3687c5fee8`, had **48,401 MiB free**, 0% utilization and no reported compute processes. The existing seed-nonuse receipts still match the T75E baseline and contain no use of the three frozen seeds in their indexed scope. The existing scratch and Box transport qualifications were reused. [Workflow receipt](workflow.json) · [T75E readiness matrix](../tide-t75e/T76.md)

**PD release gate:** the existing Kubernetes HTTP 403 finding leaves scheduler binding and guaranteed exclusivity unverified. The observed idle GPU cannot establish future isolation. Obtain scheduler-side attribution of this physical UUID to the workflow and confirmation of exclusive use for the full launch window. The guarded command still requires that evidence and a separate PD release.
