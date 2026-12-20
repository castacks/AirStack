"""Generate the review sheets from rendered JPEGs and the placement data."""
from pathlib import Path
import io,os,sys
from collections import Counter
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor
from reportlab.lib.utils import ImageReader
from PIL import Image
from generate import footprint,rectangle,CONDITIONS,reference_levels
import plan
out=Path(os.environ.get('CITY_DIR',Path(__file__).parent/'results'))
levels=reference_levels(out)
def stage(k):
    return CONDITIONS[levels[plan.DISTRICTS[k]]]
def scene_id(k):
    return plan.DISTRICTS[k]+'-'+stage(k)
W,H=1140,812
paper='#f6f4ee'
ink='#162e34'
muted='#456266'
orange='#b14224'
palette=dict(Housing='#ac7153',Retail='#e4ac52',Offices='#557c98',Hotels='#a46792',Civic='#338884',Industry='#83837e')
grades=dict(intact='#82969a',local='#dfa452',major='#bb4632')
parks='#82b45f'
def start(file,title):
    global doc
    doc=Canvas(str(out/file),pagesize=(W,H),pageCompression=1)
    doc.setTitle(title)
    doc.setAuthor('DisasterWorld')
def rect(x,y,w,h,c):
    doc.setFillColor(HexColor(c))
    doc.rect(x,y,w,h,stroke=0,fill=1)
def put(x,y,s,size=12,c=ink,bold=False,right=False):
    doc.setFillColor(HexColor(c))
    doc.setFont('Helvetica-Bold' if bold else 'Helvetica',size)
    (doc.drawRightString if right else doc.drawString)(x,y,str(s))
def page(label,title,note):
    rect(0,0,W,H,paper)
    p=doc.getPageNumber()
    doc.bookmarkPage(str(p))
    doc.addOutlineEntry(title,str(p))
    put(32,779,'DISASTERWORLD    /    URBAN EARTHQUAKE                                      '+label.upper(),11,orange,True)
    put(W-32,779,'%02d'%p,12,ink,True,True)
    put(31,733,title,31,ink,True)
    put(32,708,note,14,muted)
    rect(32,690,W-64,1,ink)
def planview(x,y,size,k,rows,damage=False):
    def draw(box,fill):
        a,b,c,d=box
        rect(x+(500+a)*size/1000,y+(500+b)*size/1000,(c-a)*size/1000,(d-b)*size/1000,fill)
    def shape(u,v,w,d,fill):
        draw(rectangle(u,v,w,d,0),fill)
    rect(x,y,size,size,'#c8cecc')
    for i in range(12):
        for j in range(12):
            if (i,j) not in plan.open_spaces(k):
                shape(*plan.center(k,i,j),68,68,'#edece5')
    if k==0:
        for i,j in plan.PLAZAS:shape(*plan.center(k,i,j),68,68,'#fbfaf6')
    if k==1:
        import math
        shape(-40,0,68,1000,'#e9e6dc')
        for j in range(200):
            t=j*5-497.5
            shape(-40+4.82*math.sin(t*.015)+1.89*math.sin(t*.047),t,26,5,'#479dba')
        for j in (1,4,6,9,11):shape(-40,j*80-480,68,16,'#aeb7b6')
    for typ,u,v,w,h,a in plan.parks(k):
        draw(rectangle(u,v,w,h,a),parks)
    for r in rows:draw(footprint(r),grades[r['damage']] if damage else palette[r['category']])
    rect(x,y-10,size*.2,2,ink)
    put(x+size*.2+5,y-12,'200 m',10,muted)
    put(x+size,y-12,'NORTH UP',9,muted,True,True)
def legend(x,y,colors,step):
    for i,(name,color) in enumerate(colors.items()):
        rect(x+i*step,y,10,10,color)
        put(x+i*step+15,y,name.title(),11,ink)
def maps():
    models=plan.designs()
    page('District plans','Three districts at the same scale',
         'Each square covers 1 km². Every district has 272 exclusive designs and shares 128 with each of its two neighbors.')
    for k,name in enumerate(plan.DISTRICTS):
        rows=plan.layout(models,k,level=levels[name])
        x=32+364*k
        put(x,646,name,21,ink,True)
        put(x,624,'528 buildings    /    '+('Intact' if not levels[name] else stage(k).title()+' earthquake'),13,muted)
        planview(x,260,348,k,rows)
        p=plan.parks(k)
        put(x,209,f'{len(p)} parks     /     {sum(w*d for _,_,_,w,d,_ in p):,} m²',16,ink,True)
        for j,s in enumerate([
           ['Small parks share blocks with buildings.','Plazas break up the street grid.'],
           ['Five bridges cross a continuous waterway.','Quays and waterfront paths take the place of parks.'],
           ['Two street grids meet at a central boulevard.','Park land occupies twelve blocks.']][k]):
            put(x,181-19*j,s,13,muted)
    legend(32,102,dict(**palette,Park=parks,Water='#479dba'),132)
    put(32,52,'Colors show the main use of each building. Footprints exclude eaves, street furniture and debris.',12,muted)
    doc.showPage()
    for k,name in enumerate(plan.DISTRICTS):
        rows=plan.layout(models,k,level=levels[name])
        counts=Counter(r['damage'] for r in rows)
        page('Earthquake assignment',name+'   /   '+stage(k).title(),
             'The map shows each building’s condition at the selected level. Layout and asset IDs stay fixed across levels.')
        planview(32,61,608,k,rows,True)
        put(694,638,'Buildings by condition',19,ink,True)
        for i,(key,c) in enumerate(grades.items()):
            y=596-36*i
            rect(694,y,14,14,c)
            put(722,y,key.title(),15)
            put(1090,y,counts[key],16,ink,True,True)
        rect(694,502,396,1,muted)
        put(694,474,'Total',15)
        put(1090,474,len(rows),16,ink,True,True)
        put(694,423,'Park footprints',19,ink,True)
        p=plan.parks(k)
        if not p:put(694,387,'No designated parks in this layout.',14,muted)
        for i,(kind,_,_,w,d,_) in enumerate(p):
            y=387-25*i
            put(694,y,f'{i+1:02}    '+kind.title(),13)
            put(963,y,f'{w} × {d} m',13,muted,False,True)
            put(1090,y,f'{w*d:,} m²',13,ink,True,True)
        put(694,70,'Building locations and IDs are in '+name+'.csv',12,muted)
        doc.showPage()
def spread(title,subtitle,images,section):
    page(section,title,subtitle)
    for i,(key,caption) in enumerate(images):
        x=72+508*(i%2)
        y=374-342*(i//2)
        doc.drawImage(str(out/(key+'.jpg')),x,y,443,295)
        put(x,y-18,caption,12,ink,True)
    doc.showPage()
def guide():
    start('districts.pdf','DisasterWorld | District plans and matched views')
    maps()
    for k,name in enumerate(plan.DISTRICTS):
        scene=scene_id(k)
        page('District photography',name+'   /   '+stage(k).title(),
             'View from '+scene+'.blend. The nearby streets and buildings use the actual district assignments.')
        doc.drawImage(str(out/(scene+'.jpg')),75,22,990,660)
        doc.showPage()
    if plan.SEED==23:
        spread('On foot in the parks','Views from the generated districts, between 1.75 and 2.1 m above the ground.',
               [('bridge','urban-03    /    Lake crossing'),('lawn','urban-03    /    Common lawn'),
                ('boardwalk','urban-03    /    Wetland walk'),('shaded-walk','urban-01    /    Shaded promenade')],'Public space')
        views=[('bus-stop','urban-01    /    Bus shelter'),('quay','urban-02    /    Floating dock'),
               ('loading','urban-03    /    Loading alley'),('heave','urban-03    /    Pavement')]
        if all((out/(key+'.jpg')).exists() for key,_ in views):
            spread('At street level','Pedestrian views from the three earthquake districts.',views,'Public space')
    for label,a,b in [('Hotel and corner market','B0885','B0461'),('Office tower and walk-up','B0686','B0001'),
                      ('Municipal library and stacks','B0966','shelves'),('Reading room and service alley','reading','alley')]:
        spread(label,'Staged asset views from matching cameras. Left shows the intact building. Right shows the major earthquake variant.',
               [(key+'-'+s,key.replace('shelves','Library stacks').title()+'    /    '+s.title()) for key in (a,b) for s in ('intact','major')],'Building studies')
    for title,pairs in [('Small parks and planting',[('pocket','Water wall courtyard   /   20 × 22 m'),('terrace','Shaded terrace   /   58 × 21 m'),('garden','Water garden   /   60 × 60 m'),('orchard','Orchard square   /   60 × 60 m')]),
        ('Play and recreation',[('play','Play square   /   60 × 60 m'),('playground','Play equipment'),('court','Tennis square   /   60 × 60 m'),('sports','Sports grounds   /   140 × 60 m')]),
        ('Multi-block landscapes',[('promenade','Tree-lined promenade   /   60 × 140 m'),('lake','Wetland boardwalk   /   60 × 140 m'),('metropolitan','District park   /   140 × 140 m'),('greenway','Curved greenway   /   60 × 140 m')])]:
        spread(title,'Intact park geometry shown in isolation with sample buildings along the street edge. See the plans for actual locations.',pairs,'Public space')
    doc.save()
def park_review():
    start('parks.pdf','DisasterWorld | Parks and public space')
    for key,name,text in [
        (scene_id(2),'urban-03   /   The district park','The 140 × 140 m park has a central lawn, a lagoon to the east and a play area near the north entrance.'),
        ('bridge','urban-03   /   The crossing','The main east-west path crosses a narrow reach of the lagoon on a timber footbridge.'),
        ('lawn','urban-03   /   The common','Trees shade the perimeter and leave the center open for informal games and picnics.'),
        ('boardwalk','urban-03   /   Wetland walk','A low boardwalk crosses the shallows in a separate two-block park in the northeast.'),
        (scene_id(0),'urban-01   /   The promenade','Two shaded paths lead from a fountain plaza to a cafe. An east-west route connects the former street crossings.'),
        ('shaded-walk','urban-01   /   Under the canopy','A pedestrian view along the promenade between the plazas.')]:
        page('Park studies',name,text)
        doc.drawImage(str(out/(key+'.jpg')),75,22,990,660)
        doc.showPage()
    spread('Play square and sports grounds','Ground-level views from '+scene_id(2)+'.',
           [('swings','Play square    /    Swings'),('shelter','Play square    /    Pergola'),
            ('basketball','Sports grounds    /    Basketball'),('pavilion','Sports grounds    /    Seating')],'Park studies')
    spread('Multi-block plans','Intact studies with sample street edges. The preceding views use the assembled layouts.',
           [('metropolitan','urban-03    /    District park'),('lake','urban-03    /    Wetland'),
            ('greenway','urban-03    /    Greenway'),('promenade','urban-01    /    Promenade')],'Park studies')
    spread('Neighborhood parks','Intact studies at the scale of a single city block or less.',
           [('pocket','Courtyard    /    20 × 22 m'),('garden','Water garden    /    60 × 60 m'),
            ('play','Playground    /    60 × 60 m'),('court','Tennis    /    60 × 60 m')],'Park studies')
    doc.save()

def gallery():
    start('catalog.pdf','DisasterWorld | 1,200 buildings and earthquake variants')
    models=plan.designs()
    for batch in range(12):
        grids=[]
        for state in ('intact','major'):
            im=Image.open(out/f'pack{batch:02}-{state}.png').convert('RGBA')
            bg=Image.new('RGB',im.size,'#e6ebe8')
            bg.paste(im,mask=im.getchannel('A'))
            jpeg=io.BytesIO()
            bg.save(jpeg,'JPEG',quality=90)
            jpeg.seek(0)
            grids.append(ImageReader(jpeg))
        for q in range(4):
            start_id=batch*100+q*25
            page(f'Collection catalog     /     pack{batch:02}.blend',f'B{start_id+1:04}  –  B{start_id+25:04}',
                 'Each pair shows the intact building on the left and major damage on the right. Thumbnails are fitted individually.')
            for j in range(25):
                m=models[start_id+j]
                x=32+(j%5)*217
                y=568-(j//5)*134
                for a,grid in enumerate(grids):
                    n=q*25+j
                    xx=x+a*102
                    doc.saveState()
                    path=doc.beginPath()
                    path.rect(xx,y,101,101)
                    doc.clipPath(path,stroke=0)
                    doc.drawImage(grid,xx-(n%10)*101,y-(9-n//10)*101,1010,1010)
                    doc.restoreState()
                put(x,y-13,m.code,10,ink,True)
                put(x+39,y-13,m.use,10,muted)
                put(x+202,y-13,str(m.levels)+'F',10,ink,True,True)
            doc.showPage()
    doc.save()
if __name__=='__main__':
    if 'maps' in sys.argv:
        start('plans.pdf','District plans')
        maps()
        doc.save()
    else:
        if 'guide' in sys.argv or len(sys.argv)==1:guide()
        if plan.SEED==23 and ('parks' in sys.argv or len(sys.argv)==1):park_review()
        if 'catalog' in sys.argv or len(sys.argv)==1:gallery()
