# M11-SIL-T55 RGB/LWIR cohort qualification

9 December 2026 UTC · ORE-MS-EXP-PER-001 · baseline `7511d27bf` ·
[T54 contract](../../m10/forecast-consumer/README.md).

**DATA GAP.** No inspected cohort had a qualified registered RGB/LWIR
decision exposure, an independent target-presence/center reference with
explicit negatives, and a recorded clock and path binding for the same
opportunity. No integration-ready or science-ready cohort was admitted.

## Existing evidence and bounded recovery

Checked the tracked research inventory, local artifact root, OSMO input
and output mounts, prior recording locations and the accessible Box
research tree. Local T54 raw fixtures and T49/T52 tracer evidence were
available. The Box M10/M11 inventories exposed historical package
sources, results and qualification material. The inspected locations
did not yield a raw PF1 or independent-render cohort with witnessed
sensor events, or a genuine RGB/LWIR cohort packet.

One bounded recovery retrieved the T22 smoke ZIP (606,163 bytes) and its
280-byte Box readback receipt. The ZIP SHA-256 matched the committed
T22 report and the receipt. ZIP integrity, the exact member roster and
all **143** member SHA-256 values passed. Running the existing reviewed
offline provenance auditor on the three smoke JSON inputs reproduced
the archived verdict byte-for-byte and rejected all six invalid
associations. The first step has no packets. The second step has only
`distance_to_image_plane` and `instance_id_segmentation` metadata
for its two render products. The ZIP contains no RGB/LWIR frame
payloads or paired target-positive and target-absent dataset. Both
products are attached to one camera and are not two qualified
spectral paths. The packet reference is native render provenance and
does not certify a spectral exposure or a clock mapping for T08.
[T22 archive and provenance](../dual-product/README.md)

The recovered inputs and outputs are under
`/root/ore-ms-artifacts/t55.xo28yB/`. The [small manifest](T55_INPUT_SHA256SUMS.txt)
pins the archive, receipt, archive member-name inventory, auditor
inputs and exact audit outputs. It is a provenance-control manifest,
with zero evaluation rows. The one recovery pass ended with this archive.
Public sources were screened through their official documentation.
No external image or dataset archive was transferred.

## Candidate, label and clock joins

Each row gives the first unresolved boundary for **integration** and,
where different, where the **causal forecast** chain stops. A timestamp
at nominal cadence, a sample identifier and a file digest cannot supply
a missing exposure or arrival record.

| Source and provenance | Sensor, time, episode and condition | Label, candidate and path binding | First unsupported boundary |
|---|---|---|---|
| PF1 and M11 independent renderer | Registered 33×25 synthetic four-band observations with experiment time and scene groups. PF1 stores the current 2,000 ms decision observation and a 1,900 ms timing control. M11 contrast/transfer fixtures carry renderer condition tags. | Separate simulated target centers and feasible support plus genuinely explicit scenario negatives within the historical fixtures. Historic A01 calibration and decision evidence are available. The raw matched observation/label packet was unavailable in the inspected workflow, and the documented times are fixture schedules. | Integration lacks original observation/label bytes with genuine observed exposure binding. Causal forecast stops at the missing same-realization issue acquisition and arrival record. [PF1 contract](../../m10/preflight/TASK_CORPUS_CONTRACT.md) · [Independent labels](../../m10/preflight/LABEL_VERIFICATION.md) · [M11 render transfer](../../m11-sil-contrast/render-transfer/README.md) |
| T09 analytic ray and T54 controls | The analytic produce path has issue detector codes, a declared 10 m ray, relative +2 s and a frozen M08 row. T54 carries authored receipt examples and frozen A01 decisions over fixed proposed candidates. | T09 target labels are synthetic transmission. T54's authored fixture identity, clock and sidecar controls are software evidence. No recorded decision exposures or independent task labels are linked to the row. | Forecast → actual target exposure. No genuine integration cohort from the controls. [T09 evidence](../receipt-replay/README.md) · [T54 inputs](../../m10/forecast-consumer/README.md) |
| Native Isaac R4, recovered T22 and T46 | R4 and T22 retain scoped geometry/native frame records. T46 has RGB stereo, depth, CameraInfo, LiDAR and ROS timing summaries plus witnessed PALM revisions. No qualified registered LWIR decision stream was found. | Scoped depth/instance metadata and known static geometry are useful provenance controls. T46's field consumer did not consume candidate data. No RGB/LWIR candidate record, task negative cohort or M08 issue-to-decision linkage. | Target exposure lacks the paired spectral observation. [R4 inventory](../retained-evidence.json) · [T22](../dual-product/README.md) · [T46](../palm-replay-live/T46_SINGLE_GPU_REPLAY.md) |
| Existing SubT-MRS SmokeRoom / ViViD++ work | Historical real visible/thermal captures and dataset-level recording IDs. SmokeRoom uses separate RGB MEI and thermal pinhole models, with smoke-scene context. Prior nominal image timestamps and pose analysis are scoped to their recording pipelines. | Prior references describe motion or pose. They supply no independently annotated target coordinates and explicit target-absent opportunities tied to the M10 grid. No witnessed M08 issue, target path or forecast receipt is shared with those captures. | Integration fails at the matched task reference and registration/exposure contract. Causal forecast also lacks an admissible issue observation and reference ray. [SmokeRoom protocol](../../../docs/research/deployment-smoke-protocol-2026-11-16.md) · [ViViD++ intake](../../../docs/research/vivid-handheld-payload-intake-2026-11-17.md) |
| ETH PLIF | Locally verified tracer ROIs and native cadence over two runs. | No RGB/LWIR perception exposure, target reference or candidate association. | Observations → candidate-specific issue and target data. [T52](../plif-observation-qualification/T52_EVIDENCE_AND_CALIBRATION.md) |
| KAIST multispectral pedestrians | Beam-splitter visible/thermal pairs, day/night driving sequences, nominal 20 Hz and tracked box correspondence. Publisher documents alignment, with no native per-pair exposure events or uncertainty bound for the frozen one-pixel grid established in this pass. | Manual class boxes support detection; an explicit task target point and target-absent labels under the A01 contract were not verified. No supplied M08 issue/path and receipt join. | Integration fails at the recorded exposure and task-reference binding. Cadence or frame index cannot supply exposure or arrival. [KAIST official release](https://soonminhwang.github.io/rgbt-ped-detection/) |
| LLVIP | Author-reported time/space aligned visible and 8–14 µm pairs under low light. Publisher selected paired frames containing pedestrians and describes transferring infrared annotations to registered visible images. | Published pedestrian boxes establish a detection task. The inspected release docs did not establish frame-level exposure mapping, explicit A01 target-absent negatives, exact reference points or an M08 path/history. | Integration fails at exposure and target/negative reference qualification. [Publisher site](https://bupt-ai-cz.github.io/LLVIP/) · [Original paper](https://openaccess.thecvf.com/content/ICCV2021W/RLQ/papers/Jia_LLVIP_A_Visible-Infrared_Paired_Dataset_for_Low-Light_Vision_ICCVW_2021_paper.pdf) |
| DENSE Seeing Through Fog | RGB and FIR in separate optical frames, publisher-reported synchronization, recording-level partitions and road/chamber weather tags. The published temporal history listing is for left RGB. | Road labels use LiDAR/radar and RGB/gated annotations. The controlled fog subset explicitly labels RGB and gated **NIR**. The release documents FIR as a reference image and the transformations as calibration inputs. No independent co-registered RGB/FIR A01 target center/negative set, exact paired exposure records or eligible same-ray M08 issue source verified. | Integration fails at the FIR candidate-to-reference and exposure join. Weather and RGB history alone cannot bind M08 issue inputs. [Paper](https://openaccess.thecvf.com/content_CVPR_2020/papers/Bijelic_Seeing_Through_Fog_Without_Seeing_Fog_Deep_Multimodal_Sensor_Fusion_CVPR_2020_paper.pdf) · [Supplement](https://www.cs.princeton.edu/~fheide/AdverseWeatherFusion/figures/AdverseWeatherFusion_Supplement.pdf) · [Release schema](https://github.com/princeton-computational-imaging/SeeingThroughFog/blob/master/README.md) |

For this endpoint an independently authored target reference must
identify the target itself and its pixel position on the candidate grid.
A box center, empty annotation, pose trace or shifted projection does
not establish target support or a negative without the original
annotation and registration contract. Labels must remain in a separate
scoring store keyed by opaque opportunities, with target declaration
and file hashes frozen before decision execution. No raw labels were
passed to inference.

## Readiness and smallest next step

| Level | Verdict | Minimum missing evidence |
|---|---|---|
| Integration-ready | **NO** | One existing recorded episode with original registered RGB/LWIR bytes, sensor exposure metadata on a shared or independently mapped clock, candidate-to-observation/path identity, independently supplied target centers and explicit target-absent references. The original observation and label manifests must share a verifiable key. |
| Science-ready | **NO** | In addition to the integration packet, the same reset and supported ray need issue-only inputs, a valid frozen +2 s M08 envelope and independent proof of receipt before the target exposure, a prospectively frozen task operating rule and an adequate independent episode roster. T54's fixed test rule supplies no task operating qualification. |

The smallest next executable step is to stage **one existing episode
packet with a verified target-positive and explicit target-absent
opportunity**, hash the observation and isolated label stores, and
check each candidate identity against the original acquisition records.
Run the frozen A01 path and T54 with forecast disabled and with context
absent, then compare the decision bytes and seal them before label
access. Stop at binding and parity. A packet without recorded forecast
arrival can qualify integration only. There is no qualified episode
packet or paired benchmark command in this workflow yet.

## Offline verification and traceability

The unchanged [T54 verifier](../../m10/forecast-consumer/verify.py)
rechecked its committed evidence using the existing raw files
(**25 controls**, **191** replay file hashes). The **11 T08** and **5
T22** receipt/provenance tests passed. Only the recovered native T22
geometry artifact was replayed. No new detector data, reference label,
forecast receipt or scientific score was produced.

To verify the recovered control from the AirStack root, set `raw` to the
local packet directory. The auditor needs only the three manifest-pinned
files in `smoke/`.

```sh
research="$PWD/ore-ms/ore-ms-research"
raw=/root/ore-ms-artifacts/t55.xo28yB
(cd "$raw" && sha256sum -c "$research/physics-sil/fusion-propagation/T55_INPUT_SHA256SUMS.txt")
python3 -B "$research/physics-sil/dual-product/audit.py" "$raw/smoke" | cmp - "$raw/reviewed-provenance-audit.json"
```

WP05/V02/V07 covers INT-09–INT-12 observation and path provenance.
WP06/V02/V08/V10 covers INT-13–INT-15 issue state, uncertainty and
forecast. WP07/V05/V09/V10 covers ML-20–ML-23 and INT-16 candidate
decision and task evidence. T54's **CONTRACT PASS** is preserved.
INT-17 remains **OPEN/HOLD** and V09/V11 remain **INCONCLUSIVE**.
T47/T34 remain **HOLD**, T35 stays closed, T50 remains **INCONCLUSIVE**
and T51/T52 retain the PLIF observation-operator limitation.
[M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) ·
[Scientific status](../../M11_SCIENTIFIC_STATUS.md)
