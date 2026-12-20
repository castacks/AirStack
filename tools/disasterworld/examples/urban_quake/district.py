"""Synthetic OSM-informed layout in metres. Grade is local to a building."""
import os
from random import Random
from math import pi
from dataclasses import dataclass
DAMAGE_SEED=int(os.environ.get('URBAN_DAMAGE_SEED','0'))

def damage_rng(key):
    """Stable substream for a single effect. Seed zero preserves the reference set."""
    return Random(f'{DAMAGE_SEED}/{key}' if DAMAGE_SEED else key)

PITCH=80
CARRIAGE=12
STATES=('intact','light','moderate','quake')
GRADES=('Unaffected','Minor','Moderate','Severe','Partial collapse')
USES=['Coffee house / flats','Software offices','Reading rooms','Hotel','Plant shop / flats','Design studio','Clinic','Bakery / flats']
NAMES=['Linden','Meridian','Atlas','Harbor','Juniper','Forma','Alder','Ember',
       'Spruce','Northline','Chapters','Pearl','Moss','Axis','Willow','Rye']
TYPES=['Brick walk-up','Stepped glass tower','Classical library','Balcony hotel',
       'Conservatory','Steel exoskeleton','Concrete clinic','Corner bakery',
       'Brownstone row','Ribbon office mid-rise','Reading hall','Art Deco tower',
       'Garden apartments','Converted brick mill','Outpatient pavilion','Sandstone row']
# Each profile gives a building's grade in the three district earthquake scenarios.
PROFILES=[(1,2,3),(0,1,3),(0,0,3),(0,2,3),(1,1,3),(1,2,3),(1,3,4),(0,0,3),
          (0,1,3),(0,0,3),(0,1,3),(0,1,3),(0,0,3),(1,2,3),(0,0,3),(0,1,3)]
PLAN={
 'SW':[(0,22,4,'peel'),(6,28,5,'shear'),(2,26,3,'spall'),(11,24,12,'drift')],
 'SE':[(7,20,3,'gable'),(13,26,3,'strip'),(1,28,18,'rack'),(12,22,5,'peel')],
 'NW':[(4,20,3,'gable'),(3,26,7,'shear'),(9,24,9,'strip'),(10,28,4,'spall')],
 'NE':[(5,24,4,'rack'),(8,22,4,'drift'),(15,24,3,'peel'),(14,26,2,'spall')]}
@dataclass(frozen=True)
class Site:
    block:str
    slot:int
    index:int
    width:int
    levels:int
    mode:str
    @property
    def i(self):return self.index%8
    @property
    def name(self):return NAMES[self.index]
    @property
    def angle(self):return pi if self.slot>=2 else 0
    @property
    def origin(self):
        return ((40 if self.block[1]=='E' else -40)+(15 if self.slot%2 else -15),
                (40 if self.block[0]=='N' else -40)+(23 if self.slot>=2 else -23),0)
    def grade(self,scenario):return (0,*PROFILES[self.index])[scenario]
sites=[Site(b,j,*v) for b,rows in PLAN.items() for j,v in enumerate(rows)]

# Fixed world-space pairs for close inspection of the service alleys.
ALLEY_VIEWS={
    'Collection':((-50.1,-41.3,1.55),(-46.56,-36.75,.99),30),
    'Landing':((-56,-36.7,4.8),(-61,-45,5.6),22),
    'Meters':((-52.75,-41.9,1.59),(-55.45,-46,1.49),29),
    'StairRun':((32,-37.2,2.12),(19,-44.22,3.65),26),
    'Pallets':((30.26,39.52,1.28),(33.9,43.31,.98),28),
    'Gallery':((-23.2,38.66,10.6),(-31,35.1,10.12),24),
    'Lane':((-67.8,39.07,1.68),(-37,41.75,3.5),24),
    'Ladder':((21,39.55,1.14),(19,35.13,4.27),18),
}

if __name__=='__main__':
    print('| Block | Parcel | Type | Width (m) | Floors | Light | Moderate | Major |')
    print('|---|---|---|---:|---:|---|---|---|')
    for s in sites:print(f'| {s.block} | {s.name} | {TYPES[s.index]} | {s.width} | {s.levels} | '+' | '.join(GRADES[s.grade(k)] for k in range(1,4))+' |')
    print(sum(s.levels for s in sites))
