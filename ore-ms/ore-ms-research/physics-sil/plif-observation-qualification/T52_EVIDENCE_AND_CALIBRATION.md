# M11-SIL-T52 evidence recovery and public PLIF calibration check

9 December 2026 UTC · baseline `4b1bd649a` · predecessor [T51](T51_PLIF_OBSERVATION_QUALIFICATION.md).

**CALIBRATION GAP REMAINS.** T51's observation operator remains unqualified.
The two PLIF records and both dictionaries are locally available and verified.

## Evidence recovery

The expected T49–T51 artifact directories, accessible local workspace paths
and OSMO input/output mounts yielded no prior packet. A read-only Box
listing of the project research tree and top-level backup directories
yielded no matching T49–T51 packet. The original T50 `SHA256SUMS`, T50
results/audit files, and T51 roster and audit artifacts remain unavailable
in this workflow. The committed reports preserve their dispositions and
published digests. T52 reacquired only the inputs needed for this check,
using the original URLs in the [committed T49 manifest](../public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json).
No native roster or timebase audit was repeated.

| File under `/root/ore-ms-artifacts/t49/` | Verified bytes | SHA-256 match against T49 |
|---|---:|---|
| `plif/enose_plif_r56.csv` | 102,368,654 | `ffe128c0df646d263218ed1be41d4f9562143c274cc6d83ec7e9f08ce0ec0571` |
| `plif/enose_plif_r59.csv` | 102,283,558 | `1528e31c4824e2750c107f903b451fffbab4afb57fe2812438f46b3a1056972f` |
| `plif-README.md` | 6,044 | `1053817aeb797911e64de4e07f7f0364647ec8f9a546cc5967467db2cc842828` |
| `plif-README_dataset.md` | 9,617 | `15fa6485e1c736b64080fed3dddd6266db267e8f3d3657031e807f0daa09933e` |

Both dictionaries also match the publisher MD5s pinned by T49.

## Public calibration inventory

The [ETH deposit](https://doi.org/10.3929/ethz-c-000782611) points to the
[publisher share](https://libdrive.ethz.ch/index.php/s/SyT3JCL9tZzcbFX).
Read-only listings of `Data/`, `Data/plif/` and `Data/plif/h5/`
show versioned combined CSVs and ten run-level HDF5 objects, with no
separate calibration packet in those listings. For each of `r56.h5`
(24,331,714,384 bytes) and `r59.h5` (24,331,628,304 bytes), the first
and last 1 MiB returned HTTP 206 with the advertised size and listing
ETag. The first range had an HDF5 signature and exposed the
`DataSets` and `General_Info` names. The last range exposed source and
wind metadata names. These are bounded byte probes, with listings,
ranges and local SHA-256 sums retained under `/root/ore-ms-artifacts/t52/`.
Full HDF5 objects and calibration arrays were not downloaded or verified.
The companion code URL returned HTTP 404 during this pass.

| Required item | Published evidence and verification limit |
|---|---|
| Head-specific no-tracer backgrounds | The descriptor describes a no-tracer acquisition. The v2 dictionary lists `/DataSets/background_laser3` and `background_laser4`. Individual background-shot distributions were not established. |
| Head-specific homogeneous flat fields | The descriptor reports a homogeneous tracer acquisition per configuration. The v2 dictionary lists `/DataSets/flatfield_laser3` and `flatfield_laser4`. These are pipeline correction images. The inspected public materials did not identify a separate common-tracer record for checking the corrected A/B response. |
| ROI footprints | The descriptor maps each housing to a rectangular ROI via a reference image. The corrected v2 dictionary assigns A to sensors 5–7 and B to 1–3. Exact pixel footprints and their binding to each run's coordinate grids were not verified. |
| Interpolation masks | The v2 dictionary lists `/Mapping/mask for interpolated areas`, where zero marks interpolated pixels, alongside the spatial grids. Mask values and their intersections with A and B were not verified. |
| Head identification | The descriptor documents alternating head firing, separate correction and a merged export with timing metadata. The CSV dictionary documents a native frame flag and no head field. A realized frame-to-head mapping for both runs was not verified. |
| Differential response or censoring | The descriptor's noise estimate uses an out-of-plume area and reports SNR at sensor locations. It provides no paired A/B residual or censoring bound at the equal-response boundary by head. The CSV validity flags refer to MOx resistance. |

[Descriptor methods, HDF5 inventory, and technical validation](https://arxiv.org/html/2604.19626v1) · [Corrected ETH v2 dictionary](https://www.research-collection.ethz.ch/bitstreams/565746f1-a7c1-4f49-9fba-ef9a59036673/download)

## Scientific decision

The minimum remaining evidence is a head-specific validation of the
relative A/B response on independent common-tracer observations, with
the realized head IDs, ROI footprints and interpolation masks bound to
both runs. It must establish a common center and bound paired residual
asymmetry or censoring around the A/B order boundary sufficiently to
separate measurement-induced asymmetry from latent asymmetry. Calibration
images used to construct the correction do not independently validate
its residual response. This pass establishes a gap in the inspected
public evidence. The bounded HDF5 probes cannot establish the absence
of undocumented fields elsewhere in those files.

No endpoint was scored and no M05–M08 acceptance criteria changed.
T50 remains INCONCLUSIVE, T47 and T34 remain HOLD, and T35 remains closed.
