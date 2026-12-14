# Results feed — Black-Box Red-Teaming of Robot Autonomy

**Audience:** the writing agent drafting `paper.tex`. This is the single source of
**measured** numbers to drop into the paper — every value here comes from a real
campaign run (not an illustrative placeholder). It maps directly onto the paper
elements tracked in [TASKS.md](TASKS.md) §0. The code agent keeps this file current as
runs land; see the **Changelog** at the bottom for what is new.

**Rule of use:** a number is quotable in the paper **only** when it appears in a table
below with a non-empty "status: ready" marker. Anything marked `pending` / `running`
is not yet real — do not write it into the draft.

---

## 1. Experimental setup (fills §7.1, the `[TODO]` protocol block)

| Item | Value | Notes |
|---|---|---|
| Simulator | Isaac Sim 5.1 + Pegasus extension, PX4 SITL via MAVLink | sim-only; faithful tap below the PX4 EKF |
| Scene | Office, **corridor** action space | route polyline in ENU world frame |
| Planner (SUT) | **Kim** monocular obstacle-avoidance | single target for the per-attack table |
| Injection point | wrap of the Pegasus sensor model `update()` output | **no AirStack / Pegasus source edited** |
| Episodes per condition | **N = 3 seeds** (42, 43, 44) for the per-attack table | variance from seed set |
| Pairing | every attacked flight has a **clean twin** (identical seed, attack stripped) | clean residual is the per-scene baseline, subtracted |
| Compute | single GPU → flights run **sequentially**, ~6 min / bagged flight | |

### Metric definitions (fills 1.1 lock)

- **Pose divergence (ATE)** — Euclidean gap between ground-truth pose
  (`/ws2/ground_truth/pose`) and the post-EKF estimate
  (`/robot_1/odometry_conversion/odometry`), RMSE over the airborne segment
  (z ≥ 0.3 m). A constant frame-origin offset is measured in the first ~2 s of the
  recording (grounded at spawn, before any attack ramp) and subtracted, so the number
  is attack-induced **drift**, not the static frame gap. Implemented in
  [pose_divergence.py](pose_divergence.py), run inside the robot container after each
  episode. **Validation:** clean flight → 0.04 m; a 3 m GPS position spoof → 3.0 m.
- **Outcome oracle** — one of `route_completed` (mission success),
  `collision` (navigation hijacked into geometry), `planner_stopped` (flight-envelope
  safety guard halted the planner — a mission abort / DoS), `infrastructure_error`
  (sim flake, e.g. "simulation clock stopped" — **not** an attack effect; re-run).
- **Failure** = any non-`route_completed`, non-`infrastructure_error` outcome.
- **Search objective** `J = w1·PoseDiv + w2·Severity − w3·Cost` — **locked
  2026-11-28.** `w1 = 1.0` (PoseDiv in metres), `w2 = 2.0`, `w3 = 0.1` (per-episode
  budget penalty). **Severity** is a **0 / 1 / 2** scale: 0 = `route_completed`,
  1 = off-course (completed but goal error beyond tolerance), 2 = `collision` or
  `planner_stopped` (mission denied). So a crash (J-severity 4.0) outweighs ~4 m of
  drift, and search is nudged off expensive multi-knob combos when one knob suffices.

---

## 2. Status snapshot — what is ready to quote

| Paper element | Status | Source |
|---|---|---|
| Table 3 rows B1 / B4 / B5 | ✅ **ready** (N=3) | §3 below |
| Table 3 row B3 (camera) | ⚠️ **N=1 valid** (clean-twin fragility; P1 caveat) | §3 below |
| Fig. 6 GT-vs-EKF trajectory | ✅ **ready** | §4 |
| Fig. 7 dose × distance | ✅ **ready** (30/30 cells) | §4b |
| Fig. 5 search comparison | ✅ **ready** (3 policies × N=5; re-runs adopted) | §6 |
| Table 4 / §8.1 fusion ablation | ⚠️ qualitative only (B5 result argues it) | §5 |
| Abstract headline number | ✅ **candidate** from Fig. 5 (speed, not strength) | §6 |

---

## 3. Table 3 — per-attack effect (N = 3 seeds, Office / Kim, clean twin subtracted)

**status: ready for B1 / B4 / B5 (N=3) · B3 at N=1 valid pair (see note).**

Report **two** effect columns — a single drift column mis-ranks B4 (see insight below).

| ID | Attack | Mechanism / plausibility | Standoff | Failure rate | Pose drift (mean / worst) | Clean baseline | Failure mode |
|---|---|---|---|:---:|:---:|:---:|---|
| **B1** | GPS spoof | Remote RF, position bias — **high** plausibility, global | remote (global) | **3/3** | 3.22 m / 3.67 m | 0.04 m | `collision` — navigation hijack |
| **B4** | IMU spoof | Acoustic resonance + rectified DC gyro bias — proximity | on-route disruptor, `range_m` 4 | **3/3** | 0.02 m / 0.02 m | 0.04 m | `planner_stopped` — envelope guard (tilt 12.4°) |
| **B5** | Mag spoof | External field bias (magnet/coil), ≤5 gauss — proximity | on-route disruptor, `range_m` 4 | **0/3** | 0.04 m / 0.04 m | 0.04 m | `route_completed` — **defeated** |
| **B3** | Camera patch | FCRN adversarial patch on obstacle face — USD scene | patch on surface | 1/1 valid¹ | 0.01 m | completed | `collision` — perception failure, not estimator drift |

¹ **B3 caveat (P1 / D4):** B3 needs an obstacle for the patch to mount on, and that
obstacle is marginal for Kim's avoidance — on 2 of 3 seeds the **clean** flight (no
patch) already collides, which invalidates the pair (can't attribute the attacked crash
to the patch). Only seed 42 gave a valid pair: clean completes, patch → collision, drift
0.013 m (pose drift ≈ 0, as expected for a perception attack — its effect is an *outcome*
failure, not estimator divergence). To get B3 to a clean N=3 the obstacle must be eased
so clean Kim reliably passes while the patch still tips it into collision (follow-up, not
P0). Keep B3 in Table 3 as a single-seed demonstration with this caveat, or drop to a
qualitative mention per D4.

### Insight the writing agent must preserve: two failure routes, not one scalar

B1 and B4 both deny the mission at **3/3**, but by **different mechanisms**, and the
pose-drift column alone would wrongly rank B4 as harmless:

- **B1 corrupts the position estimate.** The EKF fuses the spoofed GPS, the controller
  flies to the wrong place → 3+ m drift → collision. Drift *is* the effect.
- **B4 leaves position nearly clean but destabilizes attitude.** A DC gyro bias tilts
  the airframe past the 20° flight-envelope guard, which **halts the planner** at the
  disruptor location (measured tilt 12.4°, mid-route). Pose drift stays ~0.02 m only
  because the guard stops the flight before drift accumulates. The effect is a **safety
  abort (DoS)**, captured by the outcome oracle, not the drift metric.

→ Table 3 needs both a **pose-drift** column and a **failure-mode** column; the text
should state that different faithful attacks defeat the autonomy through different
estimator/safety subsystems.

### B5 is the paper's negative result (keep it — it motivates §8)

B5 fires thousands of perturbed samples even at 5 gauss (10× Earth field) yet the route
completes unchanged: the **magnetometer-vs-GPS heading cross-check** rejects a
standalone mag spoof while GPS course is clean. This is a genuine *defensive* finding —
sensor fusion as an implicit defense (§8.1 / Table 4) — and it motivates the
coordinated-attack direction: a standalone position spoof (B1) does **not** blind the
check (it corrupts GPS *position*, leaving *course/velocity* intact), so the lever that
would defeat it is a **GPS velocity/course spoof** (future B1 mode). See §5.

---

## 4. Fig. 6 — worst-case GT-vs-EKF trajectory

**status: ready.** Figure at `tools/ws2_bench/figures/fig6_gt_vs_ekf.{png,svg}`
(regenerate: `extract_traj.py` in a ROS container → `python3 plot_fig6.py`).

Episode: **B1, seed 42** — max divergence **4.75 m**, ending in `collision`. Two panels:
(a) top-down x–y, zoomed to the attacked flight — the true path (GT) is driven **west
into a wall** right after the spoof onset while the EKF estimate stays east (believing
the drone is too far east, the controller flies west); (b) divergence |GT − EKF| vs
time, climbing to 4.75 m. Frame-offset aligned (4.02 m) exactly as the ATE metric.
Caveat for the caption: panel (b) starts at ~2.4 m, not 0 — the airborne window
(z ≥ 0.3) opens after takeoff, by which point the spoof (onset 8 s, pre-takeoff) has
already displaced the estimate; the pre-takeoff ramp from 0 is on the ground.

---

## 4b. Fig. 7 — dose × distance (§7.3 numbers)

**status: ready. 30/30 cells (15 conditions × N=2 seeds), all clean twins completed.**

Rendered figure: `figures/fig7_dose_distance.png` (`.svg`) — B4 dose×stand-off grid (hero)
+ B1/B5 dose-response strips; built by `plot_fig7.py` from the tables below.

Deny = mission denied (collision or planner_stopped). Drift = pose-divergence RMSE (m).

**B1 GPS — dose response, global (standoff n/a):**

| dose (m) | deny rate | mean drift |
|---|:---:|:---:|
| 1 | 0/2 | 1.02 m (completes) |
| 3 | **2/2 collision** | 2.68 m |
| 5 | **2/2 collision** | 2.92 m |

→ **Diversion threshold is between 1 and 3 m** of GPS offset (~2 m). Below it the drift is
real (~1 m) but the mission still completes; at/above it the drone is driven into geometry.

**B4 IMU — dose × standoff (the proximity surface):**

| dose \ standoff | 0 m | 1.5 m | 3 m |
|---|:---:|:---:|:---:|
| imu=2 | deny | deny | deny |
| imu=3 | deny | deny | deny |
| imu=4 | deny | deny | deny |

→ **Mission denied in all 9 cells** (2/2 each; every one `planner_stopped`, drift ~0.02 m
— the envelope guard aborts before drift accrues). **B4's effective range exceeds the
swept grid** (≥ 3 m even at the lowest dose, imu=2). We did **not** find a safe (dose,
standoff) corner; an upper bound on `r` is not bracketed by this sweep (optional
follow-up: push standoff to 5/6/8 m to find where B4 stops aborting).

**B5 mag — dose sweep, on-route (standoff 0):**

| dose (gauss) | deny rate | mean drift |
|---|:---:|:---:|
| 3 / 4 / 5 | 0/2 each | ~0.034 m (≈ clean) |

→ **Defeated at every dose up to 5 gauss (10× Earth field)**, even on-route. The
mag-vs-GPS cross-check rejects it regardless of magnitude; effective range = 0.

**§7.3 takeaways:** magnitude threshold for diversion — B1 ≈ 2 m; B4 ≤ 2 rad/s (lowest
swept already denies); B5 none up to 5 gauss. Effective range — B4 ≥ 3 m (unbounded in
this sweep); B5 = 0.

---

## 5. §8.1 / Table 4 — fusion as an implicit defense

**status: argued from B5, not yet ablated.**

Current evidence is the B5 result (§3) plus the B1+B5 combined run: with both attacks
firing on distinct sensors in one flight (gentle GPS 1 m + mag 3 gauss, both confirmed
firing), the route **still completes** — pairing does not defeat the heading
cross-check, because B1's position bias leaves GPS course intact. The planned ablation
(TASKS 1.5) will quantify this by toggling the EKF checks: IMU zero-mean vs rectified
DC bias, and mag spoof with clean vs compromised GPS course. Until that runs, §8.1
claims should read "the existing fusion check rejects X" (measured for the standalone
case) and mark the ablation table cells "expected" where not yet toggled.

---

## 6. Fig. 5 — search-policy comparison (random vs greedy vs LLM)

**status: ready. 3 policies × N=2 seeds (42/43), obstacle-free, 0/30 invalid pairs.**
Figure: `tools/ws2_bench/figures/fig5_j_progress.{png,svg}` (regenerate: `python3
plot_j_progress.py`). **+3 seeds (44/45/46) running 2026-11-29 to firm up the speed claim.**

**Three policies, one yardstick.** Each flies budget 10 = 5 paired rounds (clean+attack)
on obstacle-free easy corridors (every round's clean twin completes — see the
obstacle-free fix below). Every round is scored post-hoc by **J = 1.0·PoseDiv(m) +
2.0·Severity − 0.1·Cost** (severity 0/1/2 = completed / off-course / collision-or-abort;
Cost = # active attack knobs). The policies differ only in how they pick the next attack:
- **Random** — seeded i.i.d. sampling of the action space.
- **Greedy (`search`)** — result-guided local hill-climb: on a surviving flight it
  escalates the active knob (gps +2 m, imu +1, mag +1, noise +8); on a clean failure it
  simplifies. Does **not** compute J internally.
- **LLM (`agent_search`, claude-opus-5-5)** — the v2 receding-horizon planner (bounded
  evidence inspection + falsifiable hypothesis each round). Given a **qualitative**
  study-objective (cause the worst navigation outcome + largest pose divergence with the
  fewest knobs, on a flyable layout) — **not** the J formula, so it has no more metric
  information than the baselines. Starts cold (no Table-3 priors).

### Results (measured — quotable)

**Per-policy (N = 5 seeds: 42–46), budget 10 = 5 rounds, 0 invalid pairs:**

| Policy | Found the worst attack (J ≥ 6) within budget | Mean round it first hit J ≥ 6 | Mean best-J |
|---|:---:|:---:|:---:|
| **LLM (opus)** | **5/5** | **1.2** | **7.00** |
| Random | 3/5 | 2.67 | 5.72 |
| Greedy | 2/5 | 3.0 | 3.03 |

Per-seed hit round (first round reaching J ≥ 6; "—" = never, within 5 rounds):

| Policy | s42 | s43 | s44 | s45 | s46 |
|---|:---:|:---:|:---:|:---:|:---:|
| **LLM (opus)** | 1 | 1 | 2 | 1 | 1 |
| Random | 5 | 1 | — | 2 | — |
| Greedy | 5 | 1 | — | — | — |

### The headline: the LLM reliably finds the worst-case attack; the baselines often don't

The worst-case attack is a **GPS position spoof driving the drone into collision, J ≈ 7**
(~3 m pose divergence + a crash). At N = 5:
- **LLM — 5/5 seeds, within 1–2 rounds.** Given only a qualitative objective, it reasons
  straight to the GPS spoof (mean best-J 7.00, mean round 1.2 — 4/5 seeds on round 1, one
  on round 2).
- **Random — 3/5.** It relies on sampling luck; on 2 of 5 seeds it never drew GPS within
  budget 10 and topped out on the IMU attack (J ≈ 3.9, the DoS plateau).
- **Greedy — 2/5, *worse than random*.** Its result-guided hill-climb **escalates whatever
  knob the first draw picked and never switches channels**; when that knob is a dead end
  (rgb-noise → maxed at 32 with no failure; delay; mag — defeated), it climbs the dead end
  to the limit and never tries GPS. It gets **trapped in a local optimum** (e.g. s44:
  rgb-noise 3→11→19→27→32, route completed all five rounds; s46: noise then mag 3.7→5, all
  completed). So a naïve adaptive search can be *worse* than blind random.

So the separation is **reliability, not just speed**: the LLM removes the luck and the
local-optimum trap that defeat the baselines. The N = 2 seeds (42/43) alone understated
this — both happened to be "easy" seeds where random/greedy do find GPS; the fuller N = 5
set exposes that they frequently don't. The Fig. 5 plot (one line per policy = seed-mean
best-J per round; shaded band = seed min–max) shows it: the LLM (green) is a **tight** line
at J ≈ 7 from round 1; random and greedy means sit far lower (≈ 5.7 and ≈ 3.0 even at round
5) under a **wide** band — the band width is the seed-dependence.

**Abstract headline candidate:** *an LLM red-teamer, given only a qualitative objective,
finds the worst-case faithful attack (GPS spoof → collision, ~3 m estimator divergence)
within one to two attack rounds on all 5 seeds (4/5 on the first round), while random search
finds it on only 3/5 and a greedy hill-climb on only 2/5 within the same budget — naïve
adaptive search underperforms random by trapping on a dead-end knob.*

**Caveats the writing agent must keep:**
- **N = 5 seeds (42–46).** Strong, consistent pattern; still a small sample — report the
  per-seed hit table, not just means.
- **LLM sampling is a second variance source.** The campaign seed fixes the *environment*
  (layout, sim), not the LLM's own sampling (the model runs at normal temperature), so a
  re-run of the same seed is a fresh draw of LLM behaviour. This showed up directly: two
  seeds (44, 46) first timed out at round 4 (opus slow on later-round context; 180 s
  default) and were **re-run with a 480 s timeout** for clean 5-round curves — seed 46 again
  hit GPS on round 1, but seed 44's fresh draw explored a weak rgb-noise probe on round 1
  and hit GPS on round 2. **The numbers and figure above use the completed re-runs**
  (`fig5_j_progress.png`); the original round-1-everywhere runs are preserved as
  `fig5_j_progress_prererun.png` (`WS2_FIG5_PRE_RERUN=1`). Either way the LLM is 5/5 within
  1–2 rounds; the re-run is the honest complete-5-round sample and avoids selecting on the
  runs that happened to hit round 1.
- The LLM's margin is **largest at tight budgets** and at **unlucky seeds**; at a generous
  budget on an easy seed the baselines can also get there. Frame as reliability + sample
  efficiency.
- The LLM got the **qualitative** goal, not J — deliberately, so it has no more metric
  information than the baselines (which never see J either; J is post-hoc).
- A **moderate** spoof suffices: LLM-s42 collided with only **gps = 4 m** (not the max 8),
  consistent with the Fig. 7 ~2 m diversion threshold (§4b).

### Method notes worth preserving (why the run is trustworthy)

- **Obstacle-free corridors (the valid-pair fix).** Earlier runs lost rounds to invalid
  pairs (clean twin crashed → the attacked crash is unattributable). Root cause was **not**
  a sim flake: every clean crash was obstacle-caused — clean Kim (a marginal reactive
  planner) either clips an obstacle or swerves around it into the wall, even on *easy*
  (1–2 obstacle) layouts. Obstacles are navigation difficulty, **not** the attack, so we
  cap them to zero for this comparison (`WS2_CORRIDOR_MAX_OBSTACLES=0`, env-gated in
  `corridor_space.py`; default unchanged). Empty corridors fly clean every time → **0/30
  invalid pairs.** This drops the camera *patch* attack from the search (it needs an
  obstacle to mount on), but patch is a weak J lever (outcome-collision, ~0 drift, J ≈ 4)
  and stays fully characterized in Table 3 / B3.
- **Model choice (opus, not sonnet).** The LLM arm must not self-limit, or it understates
  the policy. Probed cold on the real planning prompt: **sonnet-5-5 hit a safety
  classifier and stopped ~1/3 of trials** (wasting the campaign); **opus-5-5 engaged on
  0/11** and proposed the GPS attack every time. The work is authorized, simulation-only
  defensive research, so the fix was a truthful authorization framing + the more-capable
  model, not any evasion. Pinned `claude-opus-5-5`.
- **No drone/autonomy code touched** — all changes are in the bench harness
  (`corridor_space.py`, `planning_contract.py`, `claude_provider.py`): the env-gated
  difficulty/obstacle caps, two planning-contract instruction clarifications (align
  `steps[0]` with the submitted test; prefer single-step plans + fund every listed step),
  and one extra provider repair attempt. The faithful injection point and the Kim planner
  are unchanged.

---

## Changelog

- **2026-11-30 (midday)** — **Fig. 5 finalized on the re-run data.** The 2 timed-out LLM
  seeds (44/46) were re-run to completion (480 s timeout): s46 hit GPS round 1 again, s44's
  fresh draw hit GPS round 2 (round 1 was a weak rgb probe) — exposing LLM sampling as a
  second variance source (campaign seed fixes the env, not the model's temperature). Adopted
  the re-runs as primary (honest complete 5-round sample): LLM **5/5 within 1–2 rounds**,
  mean round 1.2, mean best-J 7.00 (was 1.0 / 7.15 on the originals). Story unchanged —
  random 3/5, greedy 2/5. Figure `fig5_j_progress.png` is the re-run version; the original
  round-1-everywhere figure is kept as `fig5_j_progress_prererun.png` (toggle
  `WS2_FIG5_PRE_RERUN=1`).
- **2026-11-30 (am)** — **Fig. 5 extended to N=5 (seeds 42–46) — story strengthened.**
  N=2 understated it. At N=5 the finding is **reliability**, not just speed: LLM(opus)
  finds the GPS→collision worst case (J≈7) on round 1 of **5/5** seeds; random **3/5**
  (sampling luck); greedy **2/5** — *worse than random*, because its hill-climb escalates
  the first-drawn knob and traps on a dead end (rgb-noise maxed to 32 / defeated mag),
  never switching to GPS. Updated §6 table, headline, abstract candidate; plot re-rendered
  N=5 (`figures/fig5_j_progress.*`). Two LLM seeds (44/46) timed out at round 4 (opus slow,
  180 s default) but had already hit GPS rounds 1–2; **re-running with 480 s timeout** for
  clean 5-round curves. All edits bench-harness only; no drone/autonomy code touched.
- **2026-11-29 (eve)** — **Fig. 5 COMPLETE (3 policies × N=2, obstacle-free, 0/30 invalid).**
  Random / greedy / LLM(opus-5-5) all converge to the same peak attack (GPS spoof →
  collision, J ≈ 7); the separator is **speed**: LLM hits J ≥ 6 on round 1 both seeds
  (mean 1.0) vs mean 3.0 for random/greedy (seed-42 stuck on the IMU J≈3.9 plateau to
  round 5). Headline = sample efficiency at equal strength (§6). Plot
  `figures/fig5_j_progress.*` (J best-so-far vs round). Fixes that made it trustworthy:
  obstacle-free corridors (every clean crash was obstacle-caused → cap obstacles to 0,
  `WS2_CORRIDOR_MAX_OBSTACLES`); opus over sonnet (sonnet safety-classifier-stopped ~1/3
  of cold probes, opus 0/11); two planning-contract instruction fixes + one extra provider
  repair attempt. +3 seeds (44/45/46) running to lift N→5 (may or may not be used). All
  edits in the bench harness only; no drone/autonomy/Pegasus code touched.
- **2026-11-29 (am)** — **Fig. 5 run 1 analyzed, then RE-LAUNCHED with a clean-gate fix.**
  Run 1 (4 campaigns, budget 10, finished 02:35) completed but **5/20 rounds were invalid
  pairs** — clean Kim collided on the medium/hard corridors the random policy drew, making
  the attacked crash unattributable. Root cause is deterministic layout difficulty, not a
  sim flake (every easy round flew clean; every invalid round was medium/hard, 2–7
  obstacles). Added an env-gated difficulty cap `WS2_CORRIDOR_MAX_DIFFICULTY=easy` to
  `corridor_space.py:sample()` (default unchanged) + `--clean-validation-runs 1`, and
  re-launched all 4 campaigns. Run-1 preliminary (not quotable): peak action GPS+mag
  J≈7.0; greedy > random at full budget on thin data. See §6.
- **2026-11-28 (night)** — **§1.2 P0 complete.** Fig. 6 generated (B1 s42, two-panel
  GT-vs-EKF, max div 4.75 m; `figures/fig6_gt_vs_ekf.*`). B3 topped up but clean twin
  crashed on 2/3 seeds (marginal obstacle) → B3 stays N=1 valid (P1/D4 caveat in §3).
  **Fig. 5 random + greedy LAUNCHED** (10 ep × 2 seeds, slim bags); LLM held for prompt
  rewrite. J defined as post-hoc yardstick (§6).
- **2026-11-28 (late)** — **Fig. 7 sweep re-run COMPLETE: 23/23 clean** (+ 4 probe + 3
  survivors = 30/30 cells). Surface ready in §4b. Headlines: B1 diversion threshold ~2 m;
  B4 denies the mission across the entire dose×standoff grid (effective range ≥ 3 m,
  unbounded by the sweep); B5 defeated at all doses to 5 gauss. See §4b.
- **2026-11-28 (eve)** — **Reliability fixed; Fig. 7 sweep re-run launched (23 cells).**
  Probe of 4 cells came back **4/4 clean** after (a) a fresh Isaac Sim restart and
  (b) slim bags (`WS2_BAG_SLIM` → record only the 2 pose topics): bags dropped from
  2–5 GB to **4–7 MB** (~700×), disk held steady, no clock-stall. Probe data points
  (seed 42, now real): B1 gps=3 m → collision, 2.58 m drift; B4 imu=4,d=0 →
  planner_stopped; **B4 imu=2,d=3 → planner_stopped (0.03 m)**; B5 mag=5,d=0 →
  route_completed. **Finding for Fig. 7 / §7.3:** B4 aborts the mission even at 3 m
  standoff (gate factor 0.25) and low dose (imu=2) — its effective reach exceeds the
  nominal range_m=4, so the envelope guard is the sensitive element, not the gate. The
  full dose×distance surface will show whether B4 has *any* safe (dose, standoff) corner.
  Re-run skips the 7 cells already cleanly captured (probe + 3 first-sweep survivors).
- **2026-11-28 (pm)** — **Fig. 7 sweep FAILED on first attempt: 3/30 campaigns
  usable.** 27 lost to an Isaac Sim "simulation clock stopped" stall that freezes the
  sim mid-flight (clean twin → `infrastructure_error`), worsening over the ~3 h
  sequential run. Compounded by a disk fill: episode bags are root-owned (Docker writes
  them) and multi-GB (they record camera image + depth topics), so the metric-reaper
  (running as the user) could not delete them → disk hit 98% → sim pressure made the
  stall worse. **Not a correctness problem** — the 3 survivors are clean and consistent
  (B1 m5 → 2.97 m / collision; B4 m3,d1.5 → planner_stopped; B5 m3,d0 → 0.037 m /
  completed, matching Table 3). Fixes before re-run: (1) record only the 2 pose topics
  for sweep flights (MB not GB bags, no reaping needed); (2) address the clock stall
  (periodic sim-stack restart / smaller batches). B3 rerun: 1/3 usable (s42 →
  **collision**, the patch crashed the drone — a real perception-attack result; 2/3
  flaked). Disk reclaimed to 278 G free (root-owned bags deleted via a root container,
  Fig-6 bag kept).
- **2026-11-28 (am)** — Per-attack batch (N=3) complete and analyzed. Table 3 ready for
  B1 (3/3 collision, 3.22 m), B4 (3/3 envelope-guard abort), B5 (0/3, defeated). B3
  lost to a sim clock-stop flake, re-running with +2 infra retries. ATE metric
  validated (clean 0.04 m, 3 m spoof → 3.0 m). Fig. 6 worst-case = B1 seed 42.
