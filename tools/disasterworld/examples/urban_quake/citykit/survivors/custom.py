"""One-off survivor counts and site selection. No stored placement catalogue."""
from collections import Counter
from heapq import heappush, heappop

from occupancy import stream
from . import budget, workload as search_workload

MODEL = 'disasterworld.custom-search/1'
BASE = 'disasterworld.empty-benchmark/1'


exposure_for = search_workload.exposure


def workload(d, exposure, count):
    if count != 'auto' and (type(count) is not int or count < 0):
        raise ValueError('Expected auto or a nonnegative survivor count')
    affected = [r for r in exposure['sites'] if r['occupants'] and
                r['state'] != 'intact' and r['search_weight'] > 0]
    occupants = sum(r['occupants'] for r in affected)
    target = min(occupants, budget.targets(d, exposure))
    return dict(affected_occupants=occupants, affected_buildings=len(affected),
                survivor_count=count, auto_target=target,
                requested=target if count == 'auto' else count)


def plan(d, count, *, seed, period='day', scale=1., glass=True, embedded=True):
    # Keep occupancy and workload fixed when changing only the cast seed.
    pop = exposure_for(d,period,scale)
    return dict(model=MODEL, seed=seed, period=period, scale=scale, workload_model=pop['model'],
                limit=None if count=='auto' else count, glass=glass, embedded=embedded,
                status='planned', **workload(d, pop, count))


def select(sites, requested, seed, attempt):
    """Try one placement at a time, rescheduling in proportion to remaining site weight.

    attempt(uid, trial) commits a single validated person on success. Exhausted
    sites leave the queue, so even an impossible request terminates.
    """
    rng = stream(seed, 'direct', 'site order')
    taken, trials, misses = Counter(), Counter(), Counter()
    queue = []
    for uid, site in sorted(sites.items()):
        if site['mass'] > 0 and site['occupants'] > 0 and site['state'] != 'intact':
            heappush(queue, (rng.expovariate(site['mass']), uid))
    placed = 0
    while queue and placed < requested:
        time, uid = heappop(queue)
        site = sites[uid]
        if attempt(uid, trials[uid]):
            placed += 1
            taken[uid] += 1
            misses[uid] = 0
        else:
            misses[uid] += 1
        trials[uid] += 1
        if taken[uid] < site['occupants'] and misses[uid] < 4:
            rate = site['mass'] / (1 + .45*taken[uid])
            heappush(queue, (time + rng.expovariate(rate), uid))
    return taken
