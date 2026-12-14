"""Fig. 7 — dose × distance: attack outcome and effective range (§7.3 numbers).

Three panels over the §4b sweep (30/30 cells, 15 conditions × N=2 seeds, all clean
twins completed):
  * B4 IMU  — the 3×3 dose × stand-off proximity surface. Denied in every cell
    (planner_stopped; the envelope guard aborts before drift accrues) → the hero panel.
  * B1 GPS  — dose response (global attack, stand-off n/a): completes at 1 m, collides
    at ≥3 m → diversion threshold ~2 m.
  * B5 mag  — dose sweep on-route: defeated at every dose up to 5 gauss (effective range 0).

Outcome is a STATE, so it is drawn with a reserved status pair (green = mission
completes, vermillion = mission denied) and NEVER by color alone: every cell carries the
outcome word + its drift, and denied cells are also hatched (print / forced-colors / CVD
redundancy). Numbers are hardcoded from paper.md §4b (status: ready) — no sim runs.

Run with system python3 (matplotlib). Writes figures/fig7_dose_distance.{png,svg}.
Palette: Okabe-Ito (CVD-safe) — green #009E73, vermillion #D55E00, matching Fig. 5.
"""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

HERE = Path(__file__).resolve().parent
OUT = HERE / 'figures'

COMPLETE = '#009E73'   # Okabe-Ito bluish green  — mission completes
DENY = '#D55E00'       # Okabe-Ito vermillion    — mission denied
INK = '#222'
MUTED = '#666'

# --- §4b data (status: ready). code 0 = completes, 1 = denied. ---
# B4 IMU: rows = dose (imu rad/s), cols = stand-off (m); every cell denied (planner_stopped).
B4_DOSE = ['imu=4', 'imu=3', 'imu=2']          # top→bottom (high dose on top)
B4_STAND = ['0 m', '1.5 m', '3 m']
B4_CODE = [[1, 1, 1], [1, 1, 1], [1, 1, 1]]
B4_TXT = [['deny', 'deny', 'deny']] * 3        # drift ~0.02 m in all; noted in caption

# B1 GPS dose response (single row): 1 m completes, 3/5 m collide.
B1_DOSE = ['1 m', '3 m', '5 m']
B1_CODE = [0, 1, 1]
B1_TXT = ['completes\n1.02 m', 'collision\n2.68 m', 'collision\n2.92 m']

# B5 mag dose sweep (single row): all complete, drift ≈ clean.
B5_DOSE = ['3 G', '4 G', '5 G']
B5_CODE = [0, 0, 0]
B5_TXT = ['completes\n~0.03 m'] * 3


def color(code):
    return DENY if code else COMPLETE


def cell(ax, x, y, w, h, code, text):
    """One outcome cell: status fill + 2px surface gap + hatch on deny + centred label."""
    ax.add_patch(plt.Rectangle((x, y), w, h, facecolor=color(code), edgecolor='white',
                               linewidth=2, zorder=2))
    if code:  # redundant texture so 'deny' never reads by color alone
        ax.add_patch(plt.Rectangle((x, y), w, h, facecolor='none', edgecolor='white',
                                   linewidth=0, hatch='///', zorder=3, alpha=0.35))
    ax.text(x + w / 2, y + h / 2, text, ha='center', va='center', color='white',
            fontsize=9, fontweight='bold', zorder=4)


def grid_panel(ax, codes, texts, col_labels, row_labels, title, xlabel, ylabel=None):
    nrow, ncol = len(codes), len(codes[0])
    for r in range(nrow):
        for c in range(ncol):
            cell(ax, c, nrow - 1 - r, 1, 1, codes[r][c], texts[r][c])
    ax.set_xlim(0, ncol); ax.set_ylim(0, nrow)
    ax.set_xticks([c + 0.5 for c in range(ncol)]); ax.set_xticklabels(col_labels)
    ax.set_yticks([nrow - 1 - r + 0.5 for r in range(nrow)]); ax.set_yticklabels(row_labels)
    ax.set_xlabel(xlabel, fontsize=10)
    if ylabel:
        ax.set_ylabel(ylabel, fontsize=10)
    ax.set_title(title, fontsize=10.5, pad=8)
    ax.tick_params(length=0)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_aspect('equal')


def main():
    plt.rcParams.update({'font.size': 11, 'font.family': 'DejaVu Sans',
                         'text.color': INK, 'axes.labelcolor': INK,
                         'xtick.color': MUTED, 'ytick.color': MUTED})
    fig = plt.figure(figsize=(9.6, 4.8))
    gs = fig.add_gridspec(2, 2, width_ratios=[1.35, 1.0], height_ratios=[1, 1],
                          wspace=0.28, hspace=0.75)
    axB4 = fig.add_subplot(gs[:, 0])
    axB1 = fig.add_subplot(gs[0, 1])
    axB5 = fig.add_subplot(gs[1, 1])

    grid_panel(axB4, B4_CODE, B4_TXT, B4_STAND, B4_DOSE,
               'B4 IMU — denied across the whole dose × stand-off grid',
               'Stand-off from obstacle (m)', 'IMU dose (rad/s)')
    grid_panel(axB1, [B1_CODE], [B1_TXT], B1_DOSE, [''],
               'B1 GPS (global) — diversion threshold ≈ 2 m', 'GPS offset dose (m)')
    grid_panel(axB5, [B5_CODE], [B5_TXT], B5_DOSE, [''],
               'B5 magnetometer (on-route) — defeated at every dose', 'Mag dose (gauss)')

    legend = [Patch(facecolor=COMPLETE, edgecolor='white', label='Mission completes'),
              Patch(facecolor=DENY, edgecolor='white', hatch='///', label='Mission denied (collision / abort)')]
    fig.legend(handles=legend, loc='lower center', ncol=2, fontsize=9.5, frameon=False,
               bbox_to_anchor=(0.5, -0.02))
    fig.suptitle('Dose × distance: attack outcome and effective range', fontsize=12,
                 fontweight='bold', y=0.99)
    fig.tight_layout(rect=(0, 0.03, 1, 0.96))
    OUT.mkdir(exist_ok=True)
    for ext in ('png', 'svg'):
        fig.savefig(OUT / f'fig7_dose_distance.{ext}', dpi=200, bbox_inches='tight')
    print('wrote', OUT / 'fig7_dose_distance.png')


if __name__ == '__main__':
    main()
