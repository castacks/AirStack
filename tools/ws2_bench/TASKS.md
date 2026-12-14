# Paper completion tracker — Black-Box Red-Teaming of Robot Autonomy

Everything needed to take `paper.tex` from the current draft (11 pp., all results
illustrative placeholders) to a submittable RSS paper. Grounded in (a) the draft's
`[TODO]` markers, (b) the code agent's implementation-vs-briefs update, and (c) the
experimental protocol in §5–§7.

**Priorities:** `P0` = required to submit · `P1` = strengthens / likely reviewer ask
· `P2` = optional / future work (not required for this paper).

---

## 0. Status snapshot — what each paper element needs

| Paper element | Fills | Data source | Status |
|---|---|---|---|
| Abstract headline number | `[TODO]` | best search result | ❌ needs runs |
| Fig. 5 search comparison | random vs hill-climb vs LLM | campaign `history.json` | ❌ placeholder |
| Fig. 6 trajectory (GT vs EKF) | attack effect | per-episode bag (ATE) | ❌ placeholder |
| Fig. 7 dose × distance | proximity gating | magnitude/standoff sweep | ❌ placeholder |
| Table 3 per-attack results | B1/B3/B4/B5 vs baseline | `result.json` + bag | ❌ needs runs |
| Table 4 defense coverage | which defense patches what | ablation runs | ⚠️ argued, not measured |
| §8.1 fusion survival | DC-bias vs zero-mean; mag w/ clean GPS | ablation runs | ⚠️ qualitative only |
| Bibliography venues | 4 `[TODO: venue]` | lit lookup | ❌ |

Built already (code agent): faithful B1 GPS ✅, B4 IMU ✅, B5 magnetometer ✅; B3
camera exists under older schema ⚠️; random / greedy-hill-climb / LLM search
policies wired into the adaptive campaign + dashboard ✅; clean-twin baseline
pairing ✅; proximity gating + `attack_metadata` (mechanism, standoff, seed,
schedule, params, `defense_exercised`) ✅.

---

## 1. Experiments to run (P0 — the empirical core)

### 1.1 Lock the experimental protocol first
- [ ] `P0` Decide and record: **N episodes per condition, scene set, seed schedule, compute budget** (fills §7.1 `[TODO]`). Pick a seed set large enough for variance bars on the search comparison.
- [ ] `P0` Lock metric definitions: **pose divergence** (ATE between `/ws2/ground_truth/pose` and `/robot_1/odometry_conversion/odometry`), **outcome oracle** (completed / off-course / collision), and the search objective `J = w1·PoseDiv + w2·Severity − w3·Cost` (set the weights and record them).

### 1.2 Per-attack effect runs → Table 3, Fig. 6
- [ ] `P0` Run B1 (GPS), B4 (IMU), B5 (mag), B3 (camera) each vs its clean twin, **with the bag enabled** (not `--no-bag`) so pose divergence is recorded.
- [ ] `P0` Produce the GT-vs-EKF trajectory plot for a representative worst-case attack → **Fig. 6** (replaces placeholder).
- [ ] `P0` Fill **Table 3**: standoff, pose divergence (m), failure rate per attack.
- [ ] `P1` Resolve B3 camera: either port it onto the current attack schema so it emits `attack_metadata` and is comparable, or drop B3 from Table 3 / tree and note it qualitatively. (Decision D4 below.)

### 1.3 Dose × distance sweep → Fig. 7, §7.3 numbers
- [ ] `P0` Sweep **spoof magnitude** for B1/B4/B5 and **attacker standoff** for the proximity attacks (B4/B5); B1 stays global.
- [ ] `P0` Report **effective range `r`** per proximity modality and the **magnitude threshold** for a successful diversion (fills §7.3 `[TODO]`).
- [ ] `P0` Plot success vs magnitude vs standoff → **Fig. 7** (replaces placeholder).

### 1.4 Search policy comparison → Fig. 5, §7.2 (the headline experiment)
- [ ] `P0` Run **random / greedy-hill-climb / LLM** each under the same fixed episode budget and seed schedule.
- [ ] `P0` Record per-policy: **sample efficiency** (best `J` vs budget), **final impact**, **coverage** (# distinct high-`J` weak points).
- [ ] `P0` Plot best-`J`-vs-budget with variance bands → **Fig. 5** (replaces placeholder).
- [ ] `P0` Write the finding: which policy is most sample-efficient, the final-impact gaps, and whether the **LLM exploits taxonomy structure** (e.g. jumps zero-mean → DC-bias IMU without exhaustive search).
- [ ] `P0` Derive the **abstract headline number** from these results.

### 1.5 Defense / fusion-ablation runs → §8.1, Table 4
- [ ] `P0` Ablate the EKF's existing checks to quantify **fusion as an implicit defense**: IMU zero-mean vs rectified **DC bias**; single-sensor **mag spoof with clean vs compromised GPS**. Report attack survival with/without each check (fills §8.1 `[TODO]`).
- [ ] `P1` For each generalizable defense in **Table 4**, confirm the coverage cell empirically or soften the claim to "expected" where untested. (Depends on D1.)

---

## 2. Implementation / code tasks

- [ ] `P0` **Enable bag-based pose divergence.** Quick checks used `--no-bag` (GT trajectory + outcome oracle only); turn the bag on for the reported runs and add an **ATE analysis script** (true vs estimated pose) that emits the number into the per-run summary.
- [ ] `P1` **Detection metrics.** `result.json` has no `detection` / `time-to-detect` fields. Add them **only if** §8 builds detectors (D1); if §8 stays characterization-only, skip.
- [ ] `P1` **B3 camera schema port** (see 1.2 / D4).
- [ ] `P2` Instantiate deferred black-box leaves **B6 (optical-flow)**; **B2 (LiDAR)** needs a LiDAR consumer the Office scene doesn't have; **B7/B8** (link) — not required for this paper (scope is B1/B3/B4/B5), list as strengthening only.
- [ ] `P1` **Reproducibility:** confirm seed is recorded for every policy run and that a campaign can be replayed from `scenarios/*.yaml` + recorded seeds.
- [ ] `P1` **Figure-generation scripts:** replace `make_figures.py` synthetic data with loaders that read `history.json` / `result.json` / bags, so Figs. 5–7 regenerate from real runs.

---

## 3. Paper writing / production tasks

- [ ] `P0` Replace the three **illustrative placeholder figures** (5, 6, 7) with real plots; remove the "ILLUSTRATIVE" watermark.
- [ ] `P0` Clear every remaining `[TODO]` in the text (setup, per-attack claims, §7.4 discussion, §8.1 survival).
- [ ] `P0` **Bibliography:** fill the 4 `[TODO: venue]` entries (lucas2023, rueben2018, robey2024, sharma2025) and convert `thebibliography` → a real `.bib` + `\bibliography`.
- [ ] `P0` **Swap preamble** from `article` two-column to the **official RSS style file**; re-check overfull boxes and figure widths.
- [ ] `P0` **Trim to the RSS page limit** (currently 11 pp.). Candidate cuts: the three catalog tables already in appendix stay; merge Figs. 6–7; tighten §2 and §5.2.
- [ ] `P1` **Anonymization pass** for review: SUT / simulator / stack names (footnote already flags this).
- [ ] `P1` Author + affiliation block.
- [ ] `P1` Complete the appendix black-box taxonomy table rows/citations (minor `[TODO]`).
- [ ] `P2` Add a HITL / real-vehicle validation paragraph or a small experiment if reviewers will expect physical grounding (currently future work in §9).

---

## 4. Open decisions (resolve before/at drafting)

- [ ] **D1 — §8 defenses: characterize vs build.** Either (a) characterize the *existing* fusion checks via ablation (less work, honest "we measure an implicit defense"), or (b) build detectors with time-to-detect (adds a defense contribution, more work). Affects 1.5, 2 (detection metrics), Table 4 strength.
- [ ] **D2 — Appendix contents.** Last change moved **gray + black** catalogs to the appendix, leaving only white-box in the body. Confirm, or swap to **white + gray** in appendix so the black-box catalog (the focus) sits in the body. (Flagged previously.)
- [ ] **D3 — Classic search method.** Keep **greedy hill-climb** as the sole classic policy, or add Bayesian-opt / evolutionary as a second (interface is already swap-ready). Likely P2 / future.
- [ ] **D4 — Camera B3 in scope?** Port to current schema (1.2) and keep in Table 3, or drop to keep the paper to the three faithful scalar attacks (B1/B4/B5).
- [ ] **D5 — Multi-sensor coordinated attack.** The fusion finding motivates it; include a teaser experiment (strengthens the "defeats cross-checks" claim) or leave as future work (§9). Likely P2.

---

## 5. Suggested sequence

1. **Lock protocol + metrics** (1.1, D1, D2, D4) and **turn the bag on** (2).
2. **Run the core experiments** in this order: per-attack effect (1.2) → dose/distance (1.3) → search comparison (1.4) → fusion ablation (1.5).
3. **Regenerate figures from real data** (2 scripts) and **fill all tables/TODOs** (3).
4. **Production**: `.bib`, RSS style, trim to page limit, anonymize, authors.
5. (Optional, P1/P2) B6 / HITL / multi-sensor / second search method.

**Definition of done:** no `[TODO]` or "ILLUSTRATIVE" left; Figs. 5–7 and Tables 3–4
from real runs with variance; abstract carries a headline number; builds under the
RSS style within the page limit.