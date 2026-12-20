"""Size the search only from occupied sites in the simulated damage footprint."""
from . import workload


def targets(d, pop):
    if pop.get('model') != workload.MODEL:
        raise ValueError('Expected search workload. Recompute the occupied sites from the world plan.')
    n = sum(s['occupants'] for s in pop['sites'] if s['search_weight']>0)
    return min(n,workload.target(d,pop))
