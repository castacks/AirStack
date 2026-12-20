"""Wind loads sampled at actual window and roof components in parcel metres.

These dimensionless weights control synthetic damage. Their role is to give
related components correlated failures, not to predict engineering pressures.
"""
from math import ceil, cos, sin, hypot, sqrt
from random import Random

import hazards
import wind


def field(site,x,y):
    """Query the same continuous flow as the street and debris transport."""
    damage=site['wind_damage']
    if 'field' not in damage:
        if 'hazard' in site:return site['hazard']
        return dict(direction=damage['direction'],wind=damage['strength'])
    u,v=cos(site['yaw']),sin(site['yaw'])
    ox,oy=site['origin'][:2]
    return hazards.wind_at(damage['field'],ox+x*u-y*v,oy+x*v+y*u)


def count(area,capacity,level,load,seed,*,roof=False):
    """Number of distinct impact regions on exposed material before spacing."""
    if not capacity or area<=0 or level<=0 or load<=0:
        return 0
    size=(area/(265. if roof else 165.))**.65
    high=min(capacity,ceil(size*(0.,.65,1.34,2.32)[level]*(.56+.61*load)))
    low=min(high,max(1,int(size*load*(0.,0.,.26,.54)[level])))
    rng=Random(seed+'/count')
    return sum(rng.random()<(.15+.52*load) or i<low for i in range(high))


def severity(site,load,seed):
    """Fragility varies even among neighbouring anchors under the same load."""
    level=site['wind_damage']['level']
    power=min(1.,max(0.,(load-.22)/.71))
    r=Random(seed+'/severity').random()
    major=(0.,0.,.28,.72)[level]*power**1.65 if site['grade']==2 else 0.
    moderate=(0.,.31,.65,.93)[level]*(power**.82)
    return 3 if r<major else 2 if r<moderate else 1


def _pressure(site,p,bounds):
    x,y,z,nx,ny=p
    a,b,c,d=bounds
    h=field(site,x,y)
    t=h['direction']-site['yaw']
    incidence=-(nx*cos(t)+ny*sin(t))
    # High, exposed windows and corner returns see different pressure from
    # sheltered mid-wall glazing.
    edge=min(abs(y-c),abs(y-d)) if nx else min(abs(x-a),abs(x-b))
    corner=max(0.,1.-edge/4.5)
    top=min(1.,max(0.,z)/max(site['height'],1.))
    if site['wind_damage']['event']=='tornado':
        # A track can graze just one end of a long wall. Use local wind
        # here, not the building's peak. Suction and rotating debris can
        # break return and lee glazing close to the core.
        offset=abs(h.get('track_distance',0.))/h.get('track_radius',1.)
        core=max(0.,1.-offset/1.45)
        if h['wind']<.18 or (incidence<-.32 and core<.23):return 0.
        pressure=(.34+.60*max(0.,incidence)+.48*core+.17*corner)
        return min(1.,h['wind']*sqrt(pressure)*(.94+.11*top))
    pressure=max(0.,incidence)*(.86+.17*top)+.24*corner
    if incidence<-.08 or pressure<.10:return 0.
    speed=.30*site['wind_damage']['strength']+.70*h['wind']
    return min(1.,speed*sqrt(pressure)*(.93+.17*min(1.,z/33.)))


def windows(site,panes):
    """Return (pane index, group, severity), along with one anchor per group.

    Facade candidates are (x,y,z,nx,ny). Rank a stable set of actual weak
    points before selecting the extent. A major loss can involve many panes.
    """
    damage=site['wind_damage']
    level=damage['level']
    if not site['grade'] or not level or not panes:return [],[]
    key=damage['seed']+'/facade'
    a,b,c,d=box=wind.bounds(site)
    load=[_pressure(site,p,box) for p in panes]
    ranked=[]
    for i,p in enumerate(panes):
        if load[i]<=.055:continue
        label=key+'/'+'/'.join(f'{x:.3f}' for x in p)
        ranked.append((Random(label+'/joint').expovariate(load[i]**3),label,i))
    if not ranked:return [],[]
    faces={panes[i][3:] for _,_,i in ranked}
    area=sum((d-c if nx else b-a)*site['height'] for nx,ny in faces)
    if damage['event']=='tornado':
        # Scale the opportunities to the fraction of glazed bays in the
        # swath. Do not count the unexposed length of a warehouse or school.
        area*=len(ranked)/sum(p[3:] in faces for p in panes)
    strength=.58*damage['strength']+.42*max(load)
    budget=count(area,len(ranked),level,strength,key)
    def gap(p,q):
        return hypot(p[0]-q[0],p[1]-q[1],1.15*(p[2]-q[2]))
    anchors=[]
    for _,label,i in sorted(ranked):
        p=panes[i]
        if any(gap(p,panes[j])<4.65 for j,_,_ in anchors):continue
        grade=severity(site,load[i],label)
        spans=(0.,1.34,4.32,7.86) if damage['event']=='tornado' else (0.,1.21,3.78,6.72)
        radius=spans[grade]*Random(label+'/span').uniform(.78,1.28)
        anchors.append((i,grade,radius))
        if len(anchors)>=budget:break
    members=[]
    for _,label,i in ranked:
        p=panes[i]
        opts=[(gap(p,panes[j])/r,n,g) for n,(j,g,r) in enumerate(anchors)
              if p[3:]==panes[j][3:]]
        if not opts:continue
        dist,n,grade=min(opts)
        if dist>1.17 or (dist and Random(label+'/reach').random()>.985-.67*dist**1.66):continue
        members.append((n,dist,i,grade))
    # Put centres first within each group for reproducible debris provenance.
    return [(i,n,g) for n,_,i,g in sorted(members)],[(i,g) for i,g,_ in anchors]


def roof_edges(site,panels):
    """Choose distinct panel faces, even when several edges share one face."""
    a,b,c,d=wind.bounds(site)
    damage=site['wind_damage']
    level=damage['level']
    key=damage['seed']+'/edge'
    strength=damage['strength']
    choices={}
    for j,(kind,score,owner,index,edge) in enumerate(panels):
        f=owner[1].data.polygons[index]
        point=f.center
        label=f'{key}/{kind}/{point.x:.3f}/{point.y:.3f}/{point.z:.3f}/{edge}'
        demand=strength*(.87+.18*max(0.,min(1.,score)))
        if damage['event']=='tornado':
            # Cope ends and shingle edges are the release points. A
            # building-centre sample misses very asymmetric hits.
            mesh=owner[1].data
            verts=list(f.vertices)
            if edge is not None:verts=[verts[edge],verts[(edge+1)%len(verts)]]
            probes=[mesh.vertices[i].co+owner[1].location for i in verts]
            flow=max((field(site,v.x,v.y) for v in probes),key=lambda h:h['wind'])
            if flow['wind']<.18:continue
            t=flow['direction']-site['yaw']
            x,y=point.x-(a+b)/2,point.y-(c+d)/2
            score=-(x*cos(t)+y*sin(t))/max(1.,hypot(x,y))
            demand=min(1.,flow['wind']*(1.+.15*score))
        weight=max(.06,.72+score)*(.85 if kind=='flashing' else 1.)
        if damage['event']=='tornado':weight=(.6+.4*weight)*demand**2
        rank=Random(label).expovariate(weight**2)
        tag=(owner,index)
        if tag not in choices or rank<choices[tag][0]:
            choices[tag]=rank,j,label,demand
    target=count((b-a)*(d-c),len(choices),level,strength,key,roof=True)
    result=[]
    for _,j,label,demand in sorted(choices.values())[:target]:
        panel=panels[j]
        result.append((panel,severity(site,demand,label)))
    return result


REGION_FIELDS = tuple(f'wind_{part}_{grade}' for part in ('facade','roof')
                      for grade in ('minor','moderate','major'))


def metrics(part):
    """Count measured regions, never individual fragments or individual rays."""
    panes=part.get('wind_panes',0)
    grades=list(part.get('wind_region_grades',()))
    groups=list(part.get('wind_groups',()))
    severities=list(part.get('wind_severities',()))
    roofs=list(part.get('wind_roof_severities',()))
    if (len(groups)!=panes or len(severities)!=panes or set(groups)!=set(range(len(grades)))
            or len(part.get('wind_points',()))!=3*panes
            or len(part.get('wind_region_origins',()))!=3*len(grades)
            or any(grades[k]!=s for k,s in zip(groups,severities))):
        raise ValueError('Inconsistent wind region membership')
    if len(part.get('roof_points',()))!=3*len(roofs) or any(g not in (1,2,3) for g in grades+roofs):
        raise ValueError('Missing roof failure severity')
    return dict(zip(REGION_FIELDS,[values.count(i) for values in (grades,roofs) for i in (1,2,3)]))
