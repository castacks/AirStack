# MS² observation qualification

**Disposition D — data unavailable in this workspace.**

| Source | Current observation |
| --- | --- |
| Local checkout | `ore-ms/data` and `ore-ms/results` are absent. The checkout has the manifest-driven [MS² adapter](../../../MAC-VO-main/DataLoader/Dataset/MS2.py), test and inspection code, historical result summaries and calibration/timing references. No staged `sync_data` image tree, native calibration file or segment archive was found in the inspected roots. |
| Mounts and artifacts | `/mnt`, `/media`, and `/osmo/data/{input,output,benchmarks}` were empty. The local research artifact directory held the rejected T95 synthetic run, with no MS² observations. |
| Historical source records | [EXP-041](../../../experiments/EXP-041-ms2-night-pilot.md) reports rectified 1224×384 RGB and 640×256 native uint16 LWIR stereo images, with nominal baselines 0.299184 m and 0.303900 m for that pilot. [EXP-045](../../../experiments/EXP-045-ms2-reference-protocol.md) documents timestamp and pose-convention limits. These are historical records. No matching calibration or actual pose series could be verified against current image bytes. |
| Box | The earlier session verified read access to the [project folder](https://app.box.com/folder/428559630945) and its backups listing. [EXP-057](../../../experiments/EXP-057-ms2-day-cross-modal-replication.md) historically verified the recovery archive at `ore-ms/backups/2026-10-25-exp-048` and its member hashes. EXP-048 originally staged 20 frames per stream. [EXP-049](../../../experiments/EXP-049-ms2-day-later-windows.md) records `ore-ms/backups/2026-10-25-exp-049` for bounded later windows. Current Box membership and contiguous 100–300-frame coverage were unverified. The local rclone configuration failed to load. |

T98-R checked only the known EXP-048 recovery. The
[targeted receipt](TARGETED_RECOVERY.md) records the initial access
failure and the subsequent verified pilot recovery.

## Minimum pack for one bounded segment

Use one original sequence and one contiguous interval of approximately
100–300 original, unrenumbered stems. Preserve this source layout for
image and clock inputs. The odometry names below specify the logical
contents. Keep the producer's original member names and bind each pose
explicitly to the correct stem and clock in the segment manifest.

```text
<segment-root>/
  sync_data/<sequence>/calib.npy
  sync_data/<sequence>/rgb/img_{left,right}/<stem>.png
  sync_data/<sequence>/rgb/img_{left,right}_timestamp.txt
  sync_data/<sequence>/thr/img_{left,right}/<stem>.png
  sync_data/<sequence>/thr/img_{left,right}_timestamp.txt
  odom/<sequence>/<left-camera-reference>/<stem>.txt
  source-manifest.json
  provenance/
```

- Stage both RGB stereo streams for V0 and both native uint16 thermal
  stereo streams for paired V1. Include original stems, per-file hashes,
  image dimensions, dtype, and four unrounded source timestamp values
  where both modalities are supplied. Provide a stem-to-row mapping when
  trimming timestamp files. Include sequence and archive/member provenance.
- Supply the source stereo calibration for each included modality.
  Include pixel intrinsics at the exported resolution, distortion or
  rectification convention, signed left/right rigid transform with
  translation units, and the RGB–LWIR transform when cross-modal
  alignment or reference composition uses it.
- Supply independently sourced timestamped metric poses spanning the
  interval, as finite rigid 4×4 matrices or documented equivalent.
  Include reference frame, transform direction, units, clock association,
  provenance, and validity flags or gaps. One common GNSS/IMU pose series
  is sufficient if accompanied by verified rigid transforms and timestamp
  bindings to the evaluated left cameras. Otherwise supply the applicable
  left-camera reference series. The interval must contain measurable motion.
- Optional supplied depth can support a separate reference diagnostic if
  its units, validity and provenance are provided. Measured calibrated
  stereo depth does not require supplied depth labels.

## Renewed Box access

The historical access block was cleared for EXP-048. Native image
identity, four clock streams and supplied numerical calibration and
poses were verified for the 20 recorded stems. The supplied pose frame
and exact exposure association remain qualified. The limited
evaluation is recorded in [the pilot report](EMPIRICAL_VO_BASELINE.md).
