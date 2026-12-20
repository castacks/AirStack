"""Export the 24 reference search workloads before Blender checks geometry.

Run python3 survivor_demand.py from citykit. Each 1 km square uses its level
as its layout, rolling terrain, seed 23, daytime occupancy and default scale.
The weight sum includes every affected site's severity times the fourth root
of its seeded occupancy. For earthquake, grade 1 or wall contact contributes
weight 1, and grade 2 or collapse contributes 3 before occupancy weighting.
The two level 3 earthquake sums calibrate the other hazards. Final placement
may change with measured damage, accessible views and geometric capacity.
"""
import argparse
import csv
from itertools import product
from math import fsum, isclose
from pathlib import Path

import world_plan
from survivors import custom, workload


WORLD_SEED = 23
EVENTS = ('earthquake', 'fire', 'hurricane', 'tornado')


def summarize(world):
    plan = custom.plan(world, 'auto', seed=world['seed'])
    exposure = workload.exposure(world, plan['period'], plan['scale'])
    sites = exposure['sites']
    affected = [s for s in sites if s['state'] != 'intact']
    weight = fsum(s['search_weight'] for s in sites)
    return dict(
        locality=world['locality'], disaster=world['disaster'], level=world['level'],
        layout=world['layout'], width_m=world['width'], depth_m=world['depth'],
        terrain=world['terrain']['profile'], world_seed=world['seed'],
        terrain_seed=world['terrain']['seed'], period=plan['period'],
        scale=plan['scale'], workload_model=exposure['model'],
        buildings=len(sites), affected_buildings=len(affected),
        occupied_affected_buildings=plan['affected_buildings'],
        occupants=sum(s['occupants'] for s in sites),
        affected_occupants=plan['affected_occupants'],
        search_weight_sum=weight, auto_target=plan['auto_target'],
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=Path(__file__).with_suffix('.csv'))
    args = parser.parse_args()
    rows = []
    for locality, event, level in product(('urban', 'suburban'), EVENTS, (1, 2, 3)):
        world = world_plan.create(locality, 1000, 1000, event, level, WORLD_SEED,
                                  layout=level, profile='rolling')
        row = summarize(world)
        if event == 'earthquake' and level == 3:
            count, weight = workload.REFERENCE[locality]
            if row['auto_target'] != count or not isclose(row['search_weight_sum'], weight, rel_tol=1e-12):
                raise ValueError(f"Check {locality} calibration in survivors/workload.py. "
                                 f"Computed {row['auto_target']} targets and {row['search_weight_sum']} weight.")
        rows.append(row)
        print(f"{locality} {event} L{level}  {row['affected_occupants']} affected occupants  "
              f"weight {row['search_weight_sum']}  auto {row['auto_target']}", flush=True)
    with args.output.open('w', newline='', encoding='utf-8') as output:
        writer = csv.DictWriter(output, fieldnames=rows[0], lineterminator='\n')
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    main()
