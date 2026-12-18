# T98-R targeted EXP-048 recovery

**Outcome D.** Existing access could not list the historical archive.
The Box API returned HTTP 401 for the previously supplied credential on
the known [project folder](https://app.box.com/folder/428559630945).
The existing rclone configuration failed to load. The expected local
recovery manifest at
`/root/ore-ms-recovery/2026-10-25-exp-048/manifest.json` and source manifest
at `ore-ms/results/ms2-day-replication/source-manifest.json` were absent.
Current member inventory is unverified. No bytes were downloaded and no
segment or pilot was staged.

## Historical inventory

| Item | Historical evidence |
| --- | --- |
| Location and archive identity | `ore-ms/backups/2026-10-25-exp-048`, 777,347,065 bytes, SHA-256 `589b47fb91bd8bf01c905bcea581238f4f160633b6e231fecba494984010a51b`. EXP-057 verified 524 archive member hashes. |
| Recorded observations | Sequence `_2021-08-06-11-23-45`, stems `000000`–`000019`. 80 native RGB and thermal stereo images, 20 per stream. The historical backup excluded the full source archives. No evidence establishes contiguous 100–300-frame coverage at this location. |
| Calibration and timing | Source calibration, readmes, timestamps and 20 matching navigation-status files were recorded. Historical stereo calibration describes rectified cameras and horizontal baselines. Only 3/20 groups met the historical combined recorded-time diagnostic. Actual exposure association remains qualified. |
| Reference | 40 supplied left-camera pose files passed the historical rigidity screen. Pose direction, frame binding and export-time interpretation remained qualified. No independently usable metric reference was established in T98-R. |

Sources: [EXP-048 staging inventory](../../../experiments/EXP-048-ms2-day-replication.md)
and [EXP-057 read-back verification](../../../experiments/EXP-057-ms2-day-cross-modal-replication.md).

The missing inputs are the original stereo PNGs, matching calibration
and rectification records, the original per-camera timestamp files,
and timestamp-bound metric left-camera poses with their frame and
direction provenance. No source input or staging receipt can be
issued until the files are accessible.
