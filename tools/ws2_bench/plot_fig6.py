"""Fig. 6 — GT vs EKF-estimate trajectory for the worst-case attack (B1 GPS spoof, s42).

Reads the extracted GT + estimate series (extract_traj.py output), applies the same
frame-offset alignment as pose_divergence.py (offset measured over the grounded pre-attack
window, subtracted so the estimate sits in the world frame), and draws a top-down x-y
overlay: where the drone truly is (GT) vs where the EKF thinks it is (estimate). Under the
GPS spoof the two split apart and the true path is driven into collision.

Run with system python3 (has matplotlib). Writes figures/fig6_gt_vs_ekf.{png,svg}.
"""
import bisect
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = Path(__file__).resolve().parent
SP = Path('/tmp/claude-1000/-home-rebecca-Documents-AirStack/486540b8-b1b8-441b-9dc3-b588cbc0e3dc/scratchpad/sweep').parent / 'sweep'
FIG6 = Path('/tmp/claude-1000/-home-rebecca-Documents-AirStack/486540b8-b1b8-441b-9dc3-b588cbc0e3dc/scratchpad/fig6')
OUT = HERE / 'figures'
AIR_Z = 0.3


def interp(series, t):
    ts = [s[0] for s in series]
    i = bisect.bisect_left(ts, t)
    if i == 0 or i >= len(ts):
        return None
    t0, *p0 = series[i - 1]; t1, *p1 = series[i]
    a = 0. if t1 == t0 else (t - t0) / (t1 - t0)
    return [p0[k] + a * (p1[k] - p0[k]) for k in range(3)]


def aligned(gt, est, z_floor=AIR_Z):
    """Pair est->gt stamps, measure the constant frame offset over the first 2 s of the
    full recording (grounded, pre-attack), return (paired GT, offset-aligned EST).
    z_floor keeps only samples at/above that height; pass a floor below the pad to retain
    the grounded takeoff so the drawn paths emanate from the real spawn pad, not liftoff."""
    paired = [(t, g[:3], interp(est, t)) for t, *g in gt]
    paired = [(t, g, e) for t, g, e in paired if e is not None]
    t0 = paired[0][0]
    early = [(g, e) for t, g, e in paired if t - t0 <= 2.] or [(g, e) for _, g, e in paired[:10]]
    off = [sum(g[k] - e[k] for g, e in early) / len(early) for k in range(3)]
    air = [(t, g, [e[k] + off[k] for k in range(3)]) for t, g, e in paired if g[2] >= z_floor]
    return air, off


def main():
    pert = json.load(open(FIG6 / 'perturbed.json'))
    clean = json.load(open(FIG6 / 'clean.json'))
    # Retain the grounded takeoff (z_floor below the pad) so every path starts at the real
    # spawn pad and visibly diverges, instead of cutting in after liftoff where the spoof
    # (onset ~8 s, before the drone clears 0.3 m) has already displaced the attacked flight.
    air, off = aligned(pert['gt'], pert['est'], z_floor=-1e9)
    cair, _ = aligned(clean['gt'], clean['est'], z_floor=-1e9)

    gx = [g[0] for _, g, _ in air]; gy = [g[1] for _, g, _ in air]
    ex = [e[0] for _, _, e in air]; ey = [e[1] for _, _, e in air]
    cgx = [g[0] for _, g, _ in cair]; cgy = [g[1] for _, g, _ in cair]
    div = [math.dist(g, e) for _, g, e in air]
    t0 = air[0][0]; tt = [t - t0 for t, _, _ in air]
    imax = max(range(len(div)), key=lambda i: div[i])

    plt.rcParams.update({'font.size': 11, 'font.family': 'DejaVu Sans'})
    fig, (axL, axR) = plt.subplots(1, 2, figsize=(10.4, 4.3), gridspec_kw={'width_ratios': [1.25, 1]})

    # --- left: top-down, zoomed to the attacked flight ---
    axL.plot(cgx, cgy, color='#9aa0a6', lw=1.3, ls=(0, (4, 3)), label='Intended route (clean GT)', zorder=1)
    axL.plot(gx, gy, color='#d1495b', lw=2.8, label='Attacked — true path (GT)', zorder=3)
    axL.plot(ex, ey, color='#30638e', lw=2.2, ls=(0, (2, 2)), label='Attacked — EKF estimate', zorder=2)
    axL.scatter([gx[0]], [gy[0]], color='#333', s=60, marker='o', zorder=5, label='Spawn (shared pad)')
    axL.scatter([gx[-1]], [gy[-1]], color='#d1495b', s=140, marker='X', zorder=6, label='Collision (true)')
    axL.plot([gx[imax], ex[imax]], [gy[imax], ey[imax]], color='#000', lw=1.0, ls=':', zorder=4)
    axL.annotate(f'{div[imax]:.2f} m\ndivergence', xy=((gx[imax]+ex[imax])/2, (gy[imax]+ey[imax])/2),
                 xytext=(6, 16), textcoords='offset points', fontsize=9,
                 bbox=dict(boxstyle='round,pad=0.3', fc='white', ec='#888', alpha=0.9))
    allx = gx + ex + [gx[0]]; ally = gy + ey + [gy[0]]
    mx = (min(allx) + max(allx)) / 2; my = (min(ally) + max(ally)) / 2
    half = max(max(allx) - min(allx), max(ally) - min(ally)) / 2 + 1.5
    axL.set_xlim(mx - half, mx + half); axL.set_ylim(my - half, my + half)
    axL.set_xlabel('x (m, world ENU)'); axL.set_ylabel('y (m)')
    axL.set_aspect('equal'); axL.grid(True, alpha=0.25)
    axL.legend(loc='upper right', fontsize=8, framealpha=0.9)
    axL.set_title('(a) True vs estimated path (zoom)', fontsize=10)

    # --- right: divergence vs time ---
    axR.plot(tt, div, color='#d1495b', lw=2.2)
    axR.axvline(tt[imax], color='#888', lw=1.0, ls=':')
    axR.text(0.96, 0.22, f'max {div[imax]:.2f} m', transform=axR.transAxes,
             ha='right', va='center', fontsize=9, color='#555')
    axR.set_xlabel('time since spawn (s)'); axR.set_ylabel('pose divergence |GT − EKF| (m)')
    axR.grid(True, alpha=0.25); axR.set_ylim(0, max(div) * 1.1)
    axR.set_title('(b) Divergence grows under the spoof', fontsize=10)

    fig.tight_layout()
    OUT.mkdir(exist_ok=True)
    for ext in ('png', 'svg'):
        fig.savefig(OUT / f'fig6_gt_vs_ekf.{ext}', dpi=200, bbox_inches='tight')
    print('wrote', OUT / 'fig6_gt_vs_ekf.png')
    print(f'frame_offset={math.sqrt(sum(o*o for o in off)):.3f} m  max_div={div[imax]:.3f} m  '
          f'final_div={div[-1]:.3f} m  airborne_samples={len(air)}')


if __name__ == '__main__':
    main()
