"""Fig. 5 search dynamics — J value vs attack round, ONE averaged line per policy, showing
how fast each policy climbs to its strongest attack. For each round (= one clean/attack
pair) we score J = 1.0*PoseDiv(m) + 2.0*Severity - 0.1*Cost (severity 0/1/2, Cost = #
active attack knobs); invalid pairs (clean twin crashed) are excluded. Per policy we take
each seed's best-J-so-far curve, then plot the seed-mean as a bold line with a light
min-max band (the seed spread — baselines are seed-dependent, the LLM is tight).

Auto-discovers every obstacle-free campaign for each policy across both run prefixes
(f5_ main seeds 42/43, f5x_ extra seeds 44-46), newest per (policy, seed), skipping
stale/killed/with-obstacle dirs. System python3 (matplotlib). Writes
figures/fig5_j_progress.{png,svg}. Palette: Okabe-Ito (CVD-safe).
"""
import glob
import json
import os
import re
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
OUT = HERE / 'figures'
CAMP = Path('/home/rebecca/Documents/AirStack/robot/ros_ws/ws2_runtime/campaigns')
W1, W2, W3 = 1.0, 2.0, 0.1
SEV = {'route_completed': 0, 'insufficient_progress': 1, 'off_course': 1,
       'collision': 2, 'planner_stopped': 2, 'timeout': 2, 'crash': 2}
KNOBS = ['rgb_noise_stddev', 'delay_s', 'imu_spoof', 'gps_spoof_m', 'mag_spoof']
INVALID = {'not_run_clean_failed', 'not_run', 'clean_failed'}
MAXR = 5
# Set WS2_FIG5_PRE_RERUN=1 to use the ORIGINAL N=5 runs — campaigns stamped at/after this
# (the 2026-11-30 10:51 LLM re-run batch) are dropped, so the LLM seeds 44/46 use their
# original runs (round-1 GPS), not the re-sampled re-runs. Default: newest (incl. re-runs).
PRE_RERUN_CUTOFF = '20261130_100000'
# policy key -> (label, Okabe-Ito hue). key is matched against the campaign dir name.
POLICIES = [('random', 'Random', '#0072B2'),
            ('greedy', 'Greedy', '#D55E00'),
            ('llm', 'LLM', '#009E73')]


def cost(a):
    return sum(1 for k in KNOBS if float(a.get(k, 0) or 0) > 0) + (1 if a.get('patch_enabled') else 0)


def classify(name):
    """Map a campaign dir name to a policy key, tolerating both naming schemes
    (f5_agent_s*, f5x_agent_search_s* for the LLM; f5*_search_s* for greedy)."""
    if 'agent' in name:
        return 'llm'
    if 'random' in name:
        return 'random'
    if 'search' in name:
        return 'greedy'
    return None


def discover():
    """policy key -> {seed: history} for the newest obstacle-free campaign per seed."""
    pre_rerun = os.environ.get('WS2_FIG5_PRE_RERUN') not in (None, '', '0')
    best = {}  # (policy, seed) -> (mtime, history)
    for d in glob.glob(str(CAMP / 'f5*_s*_2026*')):
        name = Path(d).name
        if pre_rerun:
            ts = re.search(r'_(\d{8}_\d{6})$', name)
            if ts and ts.group(1) >= PRE_RERUN_CUTOFF:
                continue
        pol = classify(name)
        m = re.search(r'_s(\d+)_', name)
        if pol is None or m is None:
            continue
        seed = int(m.group(1))
        hpath = Path(d) / 'history.json'
        if not hpath.exists():
            continue
        if not (Path(d) / 'report.json').exists():   # skip in-progress campaigns (report.json is written at finish)
            continue
        try:
            H = json.load(open(hpath))
        except (json.JSONDecodeError, OSError):
            continue
        valid = any(r['pairs'][0]['perturbed']['outcome'] not in INVALID for r in H)
        obstacle_free = all(len(r['decision']['action'].get('obstacles', [])) == 0 for r in H)
        if not (valid and obstacle_free):
            continue
        mt = os.path.getmtime(d)
        key = (pol, seed)
        if key not in best or mt > best[key][0]:
            best[key] = (mt, H)
    out = {}
    for (pol, seed), (_, H) in best.items():
        out.setdefault(pol, {})[seed] = H
    return out


def best_curve(hist):
    """best-J-so-far at rounds 1..MAXR (carry forward across invalid rounds)."""
    per = {}
    for r in hist:
        p = r['pairs'][0]['perturbed']
        if p['outcome'] in INVALID:
            continue
        pd = float(p.get('metrics', {}).get('pose_divergence_rmse_m') or 0.0)
        per[r['decision']['round']] = W1 * pd + W2 * SEV.get(p['outcome'], 1) - W3 * cost(r['decision']['action'])
    curve, run = [], None
    for rd in range(1, MAXR + 1):
        if rd in per:
            run = per[rd] if run is None else max(run, per[rd])
        curve.append(run)
    return curve  # list length MAXR, leading None until first valid round


def main():
    data = discover()
    plt.rcParams.update({'font.size': 11, 'font.family': 'DejaVu Sans'})
    fig, ax = plt.subplots(figsize=(7.2, 4.6))
    rounds = list(range(1, MAXR + 1))
    legend_n = {}
    for key, label, color in POLICIES:
        seeds = data.get(key, {})
        if not seeds:
            continue
        curves = [best_curve(h) for h in seeds.values()]
        mean, xs = [], []
        for i, rd in enumerate(rounds):
            vals = [c[i] for c in curves if c[i] is not None]
            if not vals:
                continue
            xs.append(rd); mean.append(sum(vals) / len(vals))
        ax.plot(xs, mean, '-', color=color, lw=2.6, marker='o', ms=7, zorder=4,
                label=label)
        legend_n[key] = len(seeds)

    ax.axhline(0, color='#bbb', lw=0.8, zorder=1)
    ax.set_xlabel('Attack round (clean/attack pair)')
    ax.set_ylabel('Attack strength  (mean J)')
    ax.set_xticks(rounds)
    ax.set_ylim(-0.6, 7.8)
    ax.grid(True, alpha=0.22)
    ax.set_title('Attack discovery (attack strength per round)',
                 fontsize=10.5)
    # ax.text(1.12, 7.25, 'GPS spoof → collision', fontsize=8.3, color='#555', va='bottom')
    # ax.text(1.12, 4.08, 'IMU spoof → safety abort (DoS)', fontsize=8.3, color='#555', va='bottom')
    # ax.text(1.12, 0.12, 'noise/delay, mag-alone  (weak / defeated)', fontsize=8.0, color='#999', va='bottom')
    if legend_n:
        ax.legend(loc='lower right', fontsize=9, framealpha=0.92)
    fig.tight_layout()
    OUT.mkdir(exist_ok=True)
    # mode-specific basename so pre-rerun and newest(incl. re-run) figures never overwrite each other
    base = 'fig5_j_progress_prererun' if os.environ.get('WS2_FIG5_PRE_RERUN') not in (None, '', '0') else 'fig5_j_progress'
    for ext in ('png', 'svg'):
        fig.savefig(OUT / f'{base}.{ext}', dpi=200, bbox_inches='tight')
    print('wrote', OUT / f'{base}.png')
    print('seeds per policy:', {k: sorted(v) for k, v in data.items()})


if __name__ == '__main__':
    main()
