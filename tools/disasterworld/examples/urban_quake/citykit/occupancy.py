"""Seeded occupancy and random streams shared by scene planning and placement."""
from hashlib import sha256
import json
from random import Random

import parcel_catalog
from plan import TYPES


def stream(seed, uid, purpose):
    """An independent reproducible stream, including across Python processes."""
    key = json.dumps([seed, uid, purpose], separators=(',', ':')).encode()
    return Random(sha256(key).digest())


# FEMA Hazus Inventory Technical Manual 6.1, Table 5-32. Transfer of
# territory-specific day/night gross square feet per person as US defaults.
# None denotes unoccupied in this scenario, not a missing denominator.
_LOAD = {
    'flat': (461, 323), 'hotel': (2105, 400), 'office': (250, 12500),
    'retail': (167, 8333), 'warehouse': (900, 45000), 'industry': (590, 5900),
    'school': (71, 3571), 'clinic': (200, None), 'assembly': (75, None),
    'lobby': (None, None),
}
_USES = {
    'flat': 'flat', 'lobby': 'lobby', 'office': 'office', 'studio': 'office',
    'hotel': 'hotel', 'suite': 'hotel', 'clinic': 'clinic', 'exam': 'clinic',
    'stock': 'warehouse', 'work': 'industry', 'garage': 'industry',
    'school': 'school', 'art': 'assembly', 'hall': 'assembly',
    'market': 'retail', 'bakery': 'retail', 'cafe': 'retail', 'dining': 'retail',
    'plants': 'retail', 'books': 'retail', 'diner': 'retail', 'workshop': 'industry',
}
_URBAN = {kind: (lower, upper) for _, kind, _, _, _, lower, upper, *_ in TYPES}
_URBAN['Municipal library'] = ('hall', 'hall')  # assembly, not a retail bookshop
_HOUSES = {'cottage': 1, 'colonial': 1, 'ranch': 1, 'estate': 1, 'duplex': 2}


def _occupancy(b, period, rng):
    """Estimate occupants once per site, retaining weights for occupied floors."""
    kind = b['kind']
    rule = b.get('rule', {})
    floors = max(1, int(rule.get('levels', b.get('levels', 1))))
    night = period == 'night'
    units = b.get('dwelling_units', _HOUSES.get(kind))
    if units is None and kind in ('terrace', 'apartments') and rule.get('loss'):
        # One terrace unit spans all floors. Flats occupy just one floor.
        units = len(rule['loss']) * (floors if kind == 'apartments' else 1)
    if units is not None:
        # US Census QuickFacts 2020-24 persons per household. Scale daytime
        # attendance with the RES1 night/day area ratio instead of house size.
        mean = units * 2.53 * (1 if night else 841 / 1201)
        uses = ['flat'] * floors
        weights = [mean / floors] * floors
        basis = 'households'
    else:
        lower, upper = _URBAN.get(kind, (kind, kind))
        if kind in ('terrace', 'apartments'):
            lower = upper = 'flat'
        elif parcel_catalog.service(kind, b.get('lot', {}).get('seed', 0)):
            lower = upper = 'market'
        uses = [_USES[lower]] + [_USES[upper]] * (floors - 1)
        area = b['width'] * b['depth'] * 10.76391041671
        weights = [area / size if size else 0. for size in (_LOAD[k][night] for k in uses)]
        mean = sum(weights)
        basis = 'floor_area'
    specified = b.get('occupants')
    if isinstance(specified, dict):
        specified = specified.get(period)
    if specified is not None:
        if type(specified) is not int or specified < 0:
            raise ValueError('Occupants must be a nonnegative integer')
        if not sum(weights):
            weights = [1.] * floors
        return specified, uses, weights, 'specified'
    return int(mean + rng.random()), uses, weights, basis
