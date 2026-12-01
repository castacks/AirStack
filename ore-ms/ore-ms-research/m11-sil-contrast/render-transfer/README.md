# WP07 RGB cue transfer under independent rendering

1 December 2026 UTC. **CONTRADICTED under the locked transfer criterion.** On the fresh independent renderer, the cue removed **607/3,224** frozen A01 decoy issues and lost **277/3,232** correct A01 target issues. All losses occurred with the larger subpixel offset, ±32° roll and tight chroma optics. The earlier success remains valid for its original aligned renderer. [Prospective design](DESIGN.md) · [Prior result](../identity/README.md)

## Method, renderer and provenance

The frozen method is exactly the prior development lock at base `e17cacd85`. It retains the 24-code chroma-strength threshold, 0.7 agreement cutoff, original checker signs and pass-through on unavailable. The unchanged interface receives only RGB codes, a pixel-validity mask and frozen A01 coordinates. C0 and C2's backing A01 decision tables are byte-identical with the visible and covered scenes, preserving proposals, scores, bins, probabilities and issue decisions across arms. C1 and C2 only withhold an A01 issue upon an observed mismatch. [Locked decoder](../identity/experiment.py) · [Frozen A01 model](../../m10/experiment/model.py)

The independent renderer projects continuous geometry, rotates and translates the print in image coordinates, applies separable Gaussian optics on an 8 × 8 fine grid per pixel, then integrates the area and quantizes RGB and LWIR. Chroma mixing uses a linear movement toward channel mean. The neutral cover removes chroma while preserving luminance, thermal codes, masks and noise. The independent renderer calls no original marker drawing or decoding function. The transfer lock includes the original decoder, frozen deployment, new renderer and seeds, prospective design and independent assessment hashes. Transfer lock SHA-256 is `cdad6484e3db4128837e2175d8f5f70a1594446985d877e56dcceb37f4ade481`. [Renderer](renderer.py) · [Predeclared settings](plan.json)

## Held-out transfer result

The population is 64 independent scene clusters, each crossed with both offsets, both poses, both optical settings, both footprints and four LWIR levels. Every rendering cell has one target and one decoy per scene. Each arm therefore has 4,096 target and 4,096 decoy opportunities. Cue availability is measured on all observations with the locked decoder, including proposals that A01 withheld. Selective error is incorrect issuances divided by all issuances.

| Arm | Correct issues / 4,096 targets | False support / 4,096 decoys | Issued / abstained | Coverage | Selective error | Retained C0-correct | Rejected C0-false |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| C0 frozen | 3,232 | 3,224 | 6,456 / 1,736 | 78.8% | 49.9% | 3,232/3,232 | 0/3,224 |
| C1 visible | 2,955 | 2,617 | 5,572 / 2,620 | 68.0% | 47.0% | 2,955/3,232 | 607/3,224 |
| C2 covered | 3,232 | 3,224 | 6,456 / 1,736 | 78.8% | 49.9% | 3,232/3,232 | 0/3,224 |

C1 had an absolute false-support reduction of **14.8 percentage points** (paired 95% scene interval **9.0 to 20.9**), and an absolute correct-target change of **−6.8 points** (95% interval **−8.1 to −5.4**). It retained 91.4% of C0-correct targets. **43 of 64** eligible scenes lost at least one such issue, so the original zero-observed-loss and 5% upper-bound criterion failed. C2 was unavailable at all 8,192 opportunities and retained exactly C0's decisions. C1 observed 1,854 matches, 1,047 mismatches and 5,291 unavailable cues (35.4% available). It marked 320 genuine target proposals as mismatches, including the 277 that A01 had correctly issued. Of C0's 1,736 abstentions, all came from the frozen unqualified bin 7 on 4-pixel inputs. All issued C0 target locations met the one-pixel criterion. The 277 additional correct-target losses are attributable to the cue filter. [Independent scorer](assess.py)

### Factor and worst-cell results

Each row gives the C1 paired counts on a predeclared factor margin. The full metric artifact includes C0–C2 outcomes and paired intervals in every margin and every joint rendering cell. Intervals are descriptive per cell.

| Factor level | Correct targets retained / C0 | Decoys rejected / C0 | Cue availability |
| --- | ---: | ---: | ---: |
| Offset ±0.12 px per axis | 1,416/1,416 | 227/1,416 | 33.6% |
| Offset ±0.42 px per axis | 1,539/1,816 | 380/1,808 | 37.3% |
| Upright | 1,464/1,464 | 267/1,456 | 40.4% |
| Roll ±32° | 1,491/1,768 | 340/1,768 | 30.4% |
| Tight chroma optics | 1,339/1,616 | 462/1,612 | 66.2% |
| Broad chroma optics | 1,616/1,616 | 145/1,612 | 4.6% |
| 4 px | 1,064/1,184 | 245/1,176 | 35.4% |
| 6 px | 1,891/2,048 | 362/2,048 | 35.4% |

At 4 px, large offset, rolled and tight optics, the worst two joint cells were LWIR divisors 1 and 8, with **13/44** correct C0 issues retained in each. That is 31 lost correct targets per cell out of 64 target opportunities. The absolute target-rate change was **−48.4 points** (paired interval **−60.9 to −35.9**). Divisors 2 and 4 each retained 15/44 in the same rendering cell. Across all rendering settings, the four LWIR divisors lost 70, 68, 68 and 71 correct issues respectively. All 277 losses came from the large-offset, rolled, tight-optics intersection, across both footprints. Broad optics left 3,907 of 4,096 cues unavailable, so its high retention mostly measures pass-through. The experiment establishes sensitivity to the tested configurations. The separate effects of chroma blur and mixing remain unresolved because they changed together. Integer crop centering and sampling of a rolled checker also remain possible contributors.

### Decoy controls

| Decoy class | C0 false issues / 1,024 | C1 false issues / 1,024 | C1 rejected / C0 |
| --- | ---: | ---: | ---: |
| Marker-free | 752 | 752 | 0/752 |
| Weak checker | 744 | 744 | 0/744 |
| Copied checker | 864 | 810 | 54/864 |
| Wrong pattern | 864 | 311 | 553/864 |

All 1,024 marker-free and all 1,024 weak-marker decoy cues were unavailable. Copied markers produced 366 matches, 600 unavailable cues and 58 mismatches before A01's gate. Retaining 810/864 copied-marker false issues shows what the cue actually measures: the local appearance of the printed pattern. For scenes assigned copied decoys, the same visible filter also lost **50/872** correct target issues. Wrong-pattern decoys account for most of the reduction, at **553/607** fewer false issues. The balanced decoy mixture and measured camera assumptions define the scope of these rates. [Rendering assumptions](DESIGN.md#independent-camera-model-and-pairing)

## Evidence and next experiment

The retained bundle at `/root/ore-ms-artifacts/m11-wp07-render-transfer.QzoX54Ae/primary/` includes all 24,576 paired decision rows, all 192 scene-by-arm count rows, full rendering references and observations, both frozen decision tables and all per-stratum metrics. A fresh replay matched all 18 files byte-for-byte. Six tests passed, including renderer import and call isolation, optical controls, frozen and covered invariants, future and label swaps, complete-roster checks and independent recomputation of the aggregate and worst-cell intervals. [Tests](test_transfer.py) · [Evidence checksums](EVIDENCE_SHA256SUMS.txt)

**Next scientific experiment.** In a separately authorized offline study, isolate the crop-centering step in fresh large-offset, rolled, tight-optics pairs. Compare the locked integer-anchored crop with a diagnostic fractional crop centered solely on the observed frozen proposal. Keep the same template, thresholds, unavailable behavior and source proposals. Test whether centering alone recovers correct target decisions without erasing decoy rejection, retaining the copied and covered controls. This experiment would separate alignment error from the remaining orientation sensitivity. No centering change was applied in this study.

M05–M11 frozen evidence and current governance remain in force. M11-R1 retains conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL**, sealed geometry **NOT EXECUTED**, and INT-17 **OPEN / HOLD**. The experiment was offline and used synthetic optics. [Director disposition](../../18_RESEARCH_ROADMAP.md) · [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md)

## Reproduce

Use CPython 3.12.3 and NumPy 2.2.6 with one OpenBLAS thread. Run from the AirStack root. The original development lock can be reproduced using the [prior study](../identity/README.md#reproduce-offline).

```sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
transfer_code="$PWD/ore-ms/ore-ms-research/m11-sil-contrast/render-transfer"
transfer_dir="$(mktemp -d)"
prior=/root/ore-ms-artifacts/m11-wp07-identity.t8in6xOW/lock/rule_lock.json
python3 "$transfer_code/run_transfer.py" freeze "$transfer_dir/transfer_lock.json" --prior "$prior"
python3 "$transfer_code/run_transfer.py" run "$transfer_dir/result" --prior "$prior" --lock "$transfer_dir/transfer_lock.json"
python3 "$transfer_code/assess.py" "$transfer_dir/result"
TRANSFER_RESULT="$transfer_dir/result" TRANSFER_PRIOR="$prior" \
  python3 -m unittest discover -s "$transfer_code" -v
(cd "$transfer_dir/result" && sha256sum -c "$transfer_code/EVIDENCE_SHA256SUMS.txt")
```
