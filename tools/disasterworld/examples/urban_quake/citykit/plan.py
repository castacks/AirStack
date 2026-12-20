"""Deterministic metre-scale plan. No Blender imports required."""
from dataclasses import dataclass,asdict
from math import hypot
import csv,os
from random import Random

# Group, use, count, floor range, ground fit-out, upstairs fit-out, facade, roofs
TYPES=[
 ('Housing','Brick walk-up',36,3,5,'flat','flat','brick','flat mansard hip'),
 ('Housing','Bay-window flats',28,3,6,'flat','flat','bay','mansard hip flat'),
 ('Housing','Garden apartments',24,3,6,'flat','flat','garden','terrace hip'),
 ('Housing','Balcony apartments',30,5,10,'lobby','flat','loggia','terrace penthouse'),
 ('Housing','Loft conversion',22,3,6,'studio','flat','factory','saw flat'),
 ('Housing','Stone apartments',24,4,7,'lobby','flat','stone','mansard hip'),
 ('Housing','Residential tower',14,10,19,'lobby','flat','tower','penthouse terrace'),
 ('Housing','Live-work studios',22,2,5,'studio','flat','timber','gable flat'),
 ('Retail','Corner market',24,1,4,'market','flat','corner','flat hip'),
 ('Retail','Bakery and flats',16,2,4,'bakery','flat','bakery','gable mansard'),
 ('Retail','Sidewalk cafe',18,1,4,'cafe','flat','cafe','hip flat'),
 ('Retail','Garden shop',10,1,3,'plants','flat','greenhouse','glass'),
 ('Retail','Bookshop',12,2,4,'books','flat','book','mansard flat'),
 ('Retail','Restaurant',16,1,3,'dining','flat','arcade','hip terrace'),
 ('Offices','Glass high-rise',14,12,22,'lobby','office','glass','mast penthouse'),
 ('Offices','Ribbon offices',22,5,11,'lobby','office','ribbon','mast flat'),
 ('Offices','Design practice',18,3,7,'studio','studio','brace','saw terrace'),
 ('Offices','Deco offices',14,7,15,'lobby','office','deco','spire'),
 ('Offices','Business center',22,4,9,'lobby','office','fins','terrace penthouse'),
 ('Hotels','Grand hotel',6,8,14,'hotel','suite','grand','mansard spire'),
 ('Hotels','Business hotel',12,6,12,'hotel','suite','hotel','mast penthouse'),
 ('Hotels','Boutique inn',12,3,6,'hotel','suite','inn','gable mansard'),
 ('Hotels','Extended stay',8,4,9,'hotel','suite','resort','terrace hip'),
 ('Civic','Municipal library',4,2,4,'books','books','library','pediment'),
 ('Civic','Outpatient clinic',14,2,5,'clinic','exam','clinic','flat terrace'),
 ('Civic','School',8,2,4,'school','school','school','gable flat'),
 ('Civic','Community hall',8,1,3,'hall','hall','hall','pediment hip'),
 ('Civic','Gallery',8,1,4,'art','art','gallery','saw flat'),
 ('Industry','Distribution depot',18,1,2,'stock','stock','depot','saw flat'),
 ('Industry','Workshop',20,1,3,'work','work','workshop','gable saw'),
 ('Industry','Brick mill',12,2,5,'work','studio','mill','saw'),
 ('Industry','Service garage',12,1,2,'garage','stock','garage','gable flat')]
# (southwest block column, row, block width, block height, program)
PARKS=[
 [(2,2,1,1,'orchard'),(4,5,1,2,'promenade'),(8,9,1,1,'garden'),
  (9,3,1,1,'play'),(2,8,1,1,'court')],
 [],
 [(1,1,2,2,'metropolitan'),(5,8,1,2,'promenade'),(8,5,2,1,'sports'),
  (10,9,1,2,'lake'),(7,3,1,1,'garden'),(1,7,1,1,'play')]]
# Partial sites occupy one or two adjacent parcels, leaving the shared alley open.
INFILL={(6,10):(1,'pocket'),(6,2):(1,'pocket'),(9,8):(1,'pocket'),(1,4):(1,'pocket'),
        (5,7):(2,'terrace'),(10,7):(2,'terrace')}
PLAZAS={(5,4),(7,7),(3,10),(9,6)}
PITCH=80
SEED=int(os.getenv('DISTRICT_SEED','23'))

def park_sites(seed,k,budget):
    # Spend a fixed amount of land rather than prescribing a park count.
    # Never span the staggered boundary in layout 03. Leave streets around sites.
    rng=Random(2987*seed+k)
    programs=[(1,1,v) for v in ('garden','court','play','orchard')]
    programs.extend([(1,2,'promenade'),(1,2,'lake'),(2,1,'sports'),(2,2,'metropolitan')])
    sites=[]
    used=set()
    while budget:
        choices=[p for p in programs if p[0]*p[1]<=budget]
        w,h,kind=rng.choice(choices)
        candidates=[]
        for i in range(1,12-w):
            for j in range(1,12-h):
                if k==2 and j<6<j+h:continue
                if k==0 and any((i+a,j+b) in INFILL for a in range(w) for b in range(h)):continue
                if any((i+a,j+b) in used for a in range(-1,w+1) for b in range(-1,h+1)):continue
                candidates.append((i,j))
        if not candidates:
            # Fall back to a single block, relaxing the extra spacing if needed.
            if w*h>1:
                programs=[p for p in programs if p[:2]==(1,1)]
                continue
            candidates=[(i,j) for i in range(1,11) for j in range(1,11)
                        if (i,j) not in used and (i,j) not in INFILL]
        i,j=rng.choice(candidates)
        sites.append((i,j,w,h,kind))
        used.update((i+a,j+b) for a in range(w) for b in range(h))
        budget-=w*h
    return sites,used

if SEED!=23:
    allocation=Random(SEED)
    PARKS[0],reserved=park_sites(SEED,0,allocation.randint(3,9))
    free=[(i,j) for i in range(1,11) for j in range(1,11)
          if (i,j) not in reserved and (i,j) not in INFILL]
    PLAZAS=set(allocation.sample(free,10-len(reserved)))
    PARKS[2],_=park_sites(SEED,2,12)

@dataclass(frozen=True)
class Design:
    code:str
    category:str
    use:str
    style:str
    lobby:str
    upper:str
    levels:int
    width:int
    bays:int
    roof:str
    step:int
    window:int
    rhythm:int
    finish:int
    accent:int
    hand:int
    failure:str
    first:int
    variant:int
    @property
    def height(self):return 3.6*self.levels
    def span(self,level):
        return self.width-2*sum(level>=h for h in (self.step,self.step+4) if h>0 and self.step)
    def hit(self,l):
        if self.failure=='corner':return l>=self.first
        return self.first<=l<self.first+(2 if self.levels>4 else 1)

def designs():
    result=[]
    shapes=set()
    counts=[int(t[2]*1200/528) for t in TYPES]
    for i in sorted(range(len(TYPES)),key=lambda i:TYPES[i][2]*1200/528-counts[i],reverse=True)[:1200-sum(counts)]:
        counts[i]+=1
    for i,(cat,use,n,lo,hi,ground,upper,style,roofs) in enumerate(TYPES):
        n=counts[i]
        rng=Random(2701+i)
        for j in range(n):
            while True:
                levels=rng.randint(lo,hi)
                width=rng.choice([20,22,24,26,28])
                bays=rng.choice([5,6,7,8] if width>=24 else [4,5,6])
                roof=rng.choice(roofs.split())
                step=levels-rng.randint(2,5) if levels>=7 and width>=24 else 0
                if step and width==24 and levels-step>4:step+=1
                window=rng.randrange(4)
                rhythm=rng.randrange(3)
                key=levels,width,bays,roof,step,window,rhythm
                if key not in shapes:break
            shapes.add(key)
            failure=rng.choice(['corner','corner','infill','lower'])
            first={'corner':max(0,levels-rng.randint(1,3)), 'infill':rng.randrange(levels),'lower':0}[failure]
            result.append(Design('B%04d'%(len(result)+1),cat,use,style,ground,upper,*key,
                                 rng.randrange(6),rng.randrange(8),rng.choice((-1,1)),failure,first,j))
    return result

DISTRICTS=('urban-01','urban-02','urban-03')
CENTERS=(((5,6),),((3,4),(7,8)),((4,8),(9,3)))
def open_spaces(k):
    if k==1:return {(5,j) for j in range(12)}
    cells={(i+x,j+y) for i,j,w,h,_ in PARKS[k] for x in range(w) for y in range(h)}
    return cells|PLAZAS if k==0 else cells

def parks(k):
    out=[]
    for i,j,w,h,kind in PARKS[k]:
        if k==2 and kind=='promenade':kind='greenway'
        x,y=center(k,i,j)
        out.append((kind,x+40*(w-1),y+40*(h-1),w*80-20,h*80-20,0))
    if k==0:
        for idx,((i,j),(n,kind)) in enumerate(INFILL.items()):
            x,y=center(k,i,j)
            dx,dy=(-15 if n==1 else 0),-23
            if rotated(k,i,j):dx,dy=-dy,dx
            w,d=[(20,22),(26,20),(27,23),(23,21),(58,21),(51,23)][idx]
            out.append((kind,x+dx,y+dy,w,d,90*int(rotated(k,i,j))))
    return out

def center(k,i,j):
    # The two street grids meet along the east-west boulevard in layout 03.
    shift=0 if k!=2 else 14 if j>=6 else -14
    return ((i-5.5)*PITCH+shift,(j-5.5)*PITCH)
def rotated(k,i,j):
    if k==0:return (i in (1,2,7,8) or (j in (1,6,9) and i%2))
    if k==1:return i in (1,4,6,7,10) or j%4==3
    return (j>=6) ^ (i%3==1)
def inventory(models):
    # Each design is local to one area or shared by exactly two. Stratify by use.
    pools=[[] for _ in DISTRICTS]
    rng=Random(420)
    left=[272,272,272,128,128,128]
    owners=[(0,),(1,),(2,),(0,1),(0,2),(1,2)]
    quotas=left.copy()
    for n,m in enumerate(models):
        idx=max((i for i in range(6) if left[i]),
                key=lambda i:left[i]-(1199-n)*quotas[i]/1200+rng.random()*.7)
        for k in owners[idx]:pools[k].append(m)
        left[idx]-=1
    assert not any(left)
    return pools

def layout(models,k=0,seed=SEED,level=None):
    rng=Random(seed+k*823)
    blocks=[(i,j) for i in range(12) for j in range(12) if (i,j) not in open_spaces(k)]
    remaining=list(inventory(models)[k])
    assert len(remaining)==4*len(blocks)-(8 if k==0 else 0)==528
    records=[]
    def radius(p):return min(hypot(p[0]-a,p[1]-b) for a,b in CENTERS[k])
    blocks.sort(key=lambda p:radius(p)+rng.random()*2)
    used={}
    for i,j in blocks:
        distance=radius((i,j))
        rotate=rotated(k,i,j)
        here=used[i,j]=set()
        nearby=set().union(*(used.get((i+a,j+b),set()) for a,b in ((0,1),(1,0),(0,-1),(-1,0))))
        skip=INFILL.get((i,j),(0,))[0] if k==0 else 0
        for slot in range(skip,4):
            def score(m):
                belt={'Offices':1.8,'Housing':5.9,'Retail':4.4,'Civic':4,'Hotels':2.9,'Industry':7}[m.category]
                s=-abs(distance-belt)*.93+min(1.5,(m.levels-8)*.15)*(3-distance)*.39
                if m.category=='Industry':s+=2.7 if (i<3 or j<2,j<2,i<3 and j>5)[k] else -1
                if m.category=='Retail' and (i in (4,5) or j in (5,6)):s+=2
                if k==1 and i in (4,6) and m.category in ('Hotels','Retail','Civic'):s+=3
                if m.style in here:s-=100
                if m.style in nearby:s-=3
                return s+rng.gauss(0,1.8)
            m=max(remaining,key=score)
            remaining.remove(m)
            here.add(m.style)
            dx,dy=(15 if slot%2 else -15),(23 if slot>=2 else -23)
            if rotate:dx,dy=-dy,dx
            x,y=center(k,i,j)
            # Rank sites by a clustered intensity field, independent of placement.
            focus=((6,5),(5,7),(4,8))[k]
            exposure=rng.random()-.086*hypot(i-focus[0],j-focus[1])
            records.append(dict(**asdict(m),block=f'{chr(65+j)}{i+1:02}',slot=slot,
                                x=x+dx,y=y+dy,yaw=(180 if slot>=2 else 0)+90*int(rotate),
                                exposure=exposure))
    if level is None:level=k+1
    if level not in range(4):raise ValueError(level)
    for rank,r in enumerate(sorted(records,key=lambda r:-r['exposure'])):
        del r['exposure']
        r['damage']='major' if rank<(0,12,128,528)[level] else 'local' if rank<(0,156,348,528)[level] else 'intact'
    return sorted(records,key=lambda row:row['code'])

def write(path,records):
    with path.open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=records[0])
        writer.writeheader()
        writer.writerows(records)
if __name__=='__main__':
    from collections import Counter
    models=designs()
    print(len(models),len(TYPES),Counter(m.category for m in models),sum(m.levels for m in models))
    print(min(m.span(m.levels-1) for m in models),len(layout(models)))
