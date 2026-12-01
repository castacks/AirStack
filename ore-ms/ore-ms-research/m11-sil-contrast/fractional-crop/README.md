# M11-WP07-T05 fractional crop-centering result

1 December 2026 UTC. **H-CROP SUPPORTED in the prospectively declared offline diagnostic.** Under the previously high-loss conditions, sampling at the fractional frozen proposal recovered all **342** correct issues lost by the locked integer crop. The intervention retained all C0-correct target issues and still removed false support versus C0. Most recovered issues passed through because the cue became unavailable. [Protocol and WBS traceability](DESIGN.md) · [T04 predecessor](../render-transfer/README.md)

T05 is a local evidence task within Phase IV, M11 WP07. The authoritative WP07 references are ML-20, ML-21, ML-22, ML-23 and INT-16, under V05, V09 and V10. The [prospective design](DESIGN.md#authoritative-traceability) records the official predecessors, applicable acceptance conditions and the limited evidence contribution of each. T05 uses the existing authorized offline comparison scope.

## Controlled sampling change

The independent T04 renderer generated 64 fresh scene clusters using seed `111791`, with the same fully crossed rendering settings. C0 is unchanged A01. C1 and C2 use the same visible frame, proposal, sample-offset stencil, interpolation, validity checks, quadrant template, 24-code strength threshold and 0.7 agreement threshold. Only the center differs. C1 uses the original half-integer anchor, giving integer samples; C2 uses the exact observed A01 coordinate, giving fractional bilinear samples. C1 reproduced the original decoder on all 8,192 trials. C3 uses the fractional sampler on the covered frame and passes through when unavailable. The frozen A01 decisions were byte-identical between visible and covered inputs. Both crop arms withhold only a detectable mismatch and preserve any original A01 abstention. [Sampling and scoring](crop.py) · [Executable experiment](run_t05.py)

## Results against the locked criteria

Each arm has 4,096 target and 4,096 decoy opportunities. Coverage is the issued fraction of all 8,192 opportunities. Selective error is the incorrect fraction among issues. All C0-correct target counts use the original one-pixel localization criterion.

| Arm | Correct target issues / 4,096 | False support / 4,096 | Issued / abstained | Coverage | Selective error | C0-correct retention | Cue availability |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| C0 frozen | 3,416 | 3,424 | 6,840 / 1,352 | 83.5% | 50.1% | 100% | Unused |
| C1 integer | 3,071 | 2,852 | 5,923 / 2,269 | 72.3% | 48.2% | 89.9% | 36.9% |
| C2 fractional | 3,416 | 2,984 | 6,400 / 1,792 | 78.1% | 46.6% | 100% | 29.8% |
| C3 covered | 3,416 | 3,424 | 6,840 / 1,352 | 83.5% | 50.1% | 100% | 0% |

The primary regime has 512 target and 512 decoy opportunities. C1 retained **134/476** C0-correct issues (28.2%) and C2 retained **476/476**. The paired absolute improvement was **+66.8 percentage points** (95% scene interval **+57.0 to +76.8**). The transition consisted of 342 rescues and zero regressions. Of the rescues, **119 changed from mismatch to measured match**, and **223 changed from mismatch to weak-chroma unavailable** and passed through. The lower-stress control recovered **3 of 2,940** C0-correct issues previously withheld by C1, with zero regressions. Its absolute improvement was **+0.08 points** (95% interval **0.00 to +0.20**). Across the full cohort C2 rescued 345 original target issues, 120 as measured matches and 225 through unavailability. This isolates the chosen sampling intervention's effect on issuance. It does not separate the geometric phase shift from the averaging inherent in bilinear resampling.

In both the full population and the high-loss stratum, **0 of 64** eligible scenes lost any C0-correct target issue under C2, giving a one-sided 95% upper bound of **4.57%** against the unchanged **5%** limit. C2 rejected **440/3,424** of C0's false issues (12.9%), an absolute reduction of **10.7 points** (paired 95% interval **6.1 to 16.0**). The error trade-off against C1 remains material. C2 added **132** decoy issuances, **3.2 points** of all decoy opportunities (95% interval **1.8 to 4.9**). In the high-loss regime it added 77, taking false support from 322 to 399 out of 512 decoys, while eliminating 77 of C0's 476 false issues. All C3 decisions matched C0. [Independent evaluator](assess_t05.py)

## Strata and copied-marker ambiguity

| Group | Target issues C0 / C1 / C2 | False issues C0 / C1 / C2 | C1→C2 target rescues |
| --- | ---: | ---: | ---: |
| High loss, 4 px | 220 / 62 / 220 | 220 / 156 / 188 | 158 |
| High loss, 6 px | 256 / 72 / 256 | 256 / 166 / 211 | 184 |
| Lower-stress control | 2,940 / 2,937 / 2,940 | 2,948 / 2,530 / 2,585 | 3 |
| Copied marker block | 880 / 816 / 880 | 880 / 832 / 880 | 64 |
| Marker-free block | 872 / 770 / 872 | 880 / 880 / 880 | 102 |
| Weak marker block | 856 / 768 / 856 | 856 / 856 / 856 | 88 |
| Wrong-pattern block | 808 / 717 / 808 | 808 / 284 / 368 | 91 |

Across all strata C2 retained every C0-correct target and never rescued an original bin-7 abstention. Every copied-marker false issue in C0 also issued in C2. Across the 1,024 copied-marker decoy opportunities the fractional decoder observed 355 matches and 669 unavailable cues, with zero mismatches. The 440 false issues removed by C2 came entirely from wrong-pattern decoys. The measured outcome is scoped to one synthetic optics model, target contrast range and assigned decoy mixture. `metrics.json` preserves all predeclared rendering cells, each footprint, offset, roll, optics, decoy type and LWIR margin with individual paired intervals. Original A01 probabilities are retained for optional conditional diagnostics, with no new calibrated probability produced.

## Evidence integrity and next experiment

The retained evidence at `/root/ore-ms-artifacts/m11-wp07-t05.fA4hOHDW/primary/` contains 32,768 paired arm decisions, 24,576 cue sample traces, 768 regime × scene × arm count rows, full observations and labels, the lock and per-stratum metrics. The pre-run lock SHA-256 is `88c221296504afcec10c562cf7fe0e0feb5ac1e40cb79904306b472452a3b5a1`. The two runs reproduced all 19 files byte-for-byte. Seven tests passed, including independent bilinear-coordinate and score recomputation, strict boundary and validity behavior, hidden-label and future-record swaps, complete ledgers, copied-marker limits and interval recomputation. [Tests](test_t05.py) · [SHA-256 manifest](EVIDENCE_SHA256SUMS.txt)

**One next experiment.** Separately authorize a matched-signal roll experiment on fresh scenes. Keep fractional centering fixed and compare it with a single diagnostic orientation normalization estimated solely from current RGB pixels. Test whether recovered genuine targets become measured checker matches while preserving target retention and decoy rejection. Keep copied and covered controls and the locked template and thresholds. This addresses the pass-through mechanism before any claim of improved identity recognition.

M11-R1 retains conditional acceptance. V09/V11 remain **INCONCLUSIVE**, R4 exact cadence **FAIL**, sealed geometry **NOT EXECUTED**, and INT-17 **OPEN / HOLD**. The frozen fusion policy and acceptance criteria were preserved. [Director disposition](../../18_RESEARCH_ROADMAP.md)

## Reproduce

Use CPython 3.12.3 and NumPy 2.2.6 with one OpenBLAS thread. Run from the AirStack root using the archived original identity and T04 locks.

```sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
t05_code="$PWD/ore-ms/ore-ms-research/m11-sil-contrast/fractional-crop"
t05_dir="$(mktemp -d)"
prior=/root/ore-ms-artifacts/m11-wp07-identity.t8in6xOW/lock/rule_lock.json
transfer=/root/ore-ms-artifacts/m11-wp07-render-transfer.QzoX54Ae/transfer_lock.json
python3 "$t05_code/run_t05.py" freeze "$t05_dir/t05_lock.json" --prior "$prior" --transfer "$transfer"
python3 "$t05_code/run_t05.py" run "$t05_dir/result" --prior "$prior" --transfer "$transfer" --lock "$t05_dir/t05_lock.json"
python3 "$t05_code/assess_t05.py" "$t05_dir/result"
T05_RESULT="$t05_dir/result" T05_IDENTITY="$prior" T05_TRANSFER="$transfer" \
  python3 -m unittest discover -s "$t05_code" -v
(cd "$t05_dir/result" && sha256sum -c "$t05_code/EVIDENCE_SHA256SUMS.txt")
```
