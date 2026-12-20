"""Stable identifiers for the suburban parcel library."""
SAMPLES = {
    'cottage': ('Cottage',3,19),
    'colonial': ('Colonial house',5,17),
    'duplex': ('Two-family house',7,13),
    'ranch': ('Ranch house',4,18),
    'estate': ('Estate house',6,12),
    'terrace': ('Townhouse terrace',1,8),
    'apartments': ('Garden apartments',5,2),
    'market': ('Retail market',3,7),
    'clinic': ('Medical clinic',2,4),
    'diner': ('Roadside diner',7,2),
    'school': ('School campus',6,1),
    'workshop': ('Service workshop',3,0),
}
CONDITIONS = ('Intact','Local','Major')

# Preserve the A and B collection names used by saved plans. The extended
# seed range keeps their geometry and all legacy reference layouts stable.
COUNTS = dict(cottage=88, colonial=90, duplex=100, ranch=90, estate=82,
              terrace=80, apartments=80, market=100, clinic=30,
              diner=50, school=40, workshop=70)
FIRST = 1000
LEGACY = 'suburban-assets.blend'


def seeds(kind):
    return (*SAMPLES[kind][1:], *range(FIRST, FIRST+COUNTS[kind]-2))


def service(kind,seed):
    # The last 30 sites use a customer-facing service counter and shop windows.
    return kind=='workshop' and FIRST+38<=seed<FIRST+68


def category(kind,seed):
    if service(kind,seed):return 'Neighborhood services'
    return dict(cottage='Detached houses',colonial='Detached houses',
        ranch='Detached houses',estate='Detached houses',duplex='Duplexes',
        terrace='Townhouses',apartments='Apartment buildings',market='Retail stores',
        clinic='Medical clinics',diner='Diners',school='Schools',workshop='Workshops')[kind]


def code(kind,seed):
    i=seeds(kind).index(seed)
    key='AB'[i] if i<2 else f'-{i+1:03}'
    return f'S{list(SAMPLES).index(kind)+1:02}{key}'


def variant(kind,seed,grade):
    name='Service center' if service(kind,seed) else SAMPLES[kind][0]
    return f'{code(kind,seed)} {name} {grade} {CONDITIONS[grade]}'


def filename(kind,seed):
    if seed in SAMPLES[kind][1:]:return LEGACY
    return f'pack-{kind}-{(seed-FIRST)//50:02}.blend'


def packs():
    result={}
    for k in COUNTS:
        for s in seeds(k):
            result.setdefault(filename(k,s),[]).append((k,s))
    return result


class DesignPool:
    """Deterministic draws without replacement within each parcel type."""
    def __init__(self,layout,seed):
        from random import Random
        self.streams={k:Random(f'suburban/{layout}/{seed}/{k}') for k in COUNTS}
        self.remaining={k:[] for k in COUNTS}
        self.last={}

    def take(self,kind):
        bag=self.remaining[kind]
        if not bag:
            bag.extend(seeds(kind))
            self.streams[kind].shuffle(bag)
            if self.last.get(kind)==bag[-1]:
                bag[-1],bag[0]=bag[0],bag[-1]
        self.last[kind]=bag.pop()
        return self.last[kind]
