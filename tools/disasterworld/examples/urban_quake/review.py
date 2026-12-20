"""Build the print review, lightweight static gallery and comparison sheet."""
import base64, io, sys, html, json, textwrap
from pathlib import Path
from PIL import Image,ImageDraw,ImageFont
import reportlab
from reportlab.pdfgen import canvas
from reportlab import rl_config
rl_config.useA85=0
from reportlab.lib import colors
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from district import sites,STATES,TYPES,GRADES,ALLEY_VIEWS

source=Path(sys.argv[1])
dest=Path(sys.argv[2])
dest.mkdir(exist_ok=True,parents=True)
fonts=Path(reportlab.__file__).parent/'fonts'
for name,f in [('DW','Vera.ttf'),('DWbold','VeraBd.ttf')]:
    pdfmetrics.registerFont(TTFont(name,str(fonts/f)))
ink='#152d33'
teal='#006c65'
paper='#f9f8f4'
clay='#a83f21'
muted='#476469'
seeds={json.loads((dest/(s+'.json')).read_text()).get('damage_seed',0) for s in STATES}
if len(seeds)!=1:
    raise ValueError('Mixed damage seeds in the review directory')
seed=seeds.pop()
labels=['Intact','Light','Moderate','Major']
notes=[
 'Brickwork falls away across three storeys. Timber joists project from the broken roof above the exposed rooms.',
 'Curtain wall panels and fins shear away in a diagonal band above the podium. The spire remains in place.',
 'The left arches tear open and a fluted column breaks into drums. Inside, fallen cases spill books across the aisles.',
 'The second floor compresses on the right. The balcony stack above shifts with it.',
 'Panels fail at the west side of the glazed hall and part of the curved roof opens.',
 'The lower diagonal braces and glazing fail locally. Frame pieces and glass fall across the approach.',
 'The lower storeys crush unevenly. Compare the sloping roofline with the reception ceiling on the next page.',
 'The bakery loses upper corner bays and a chimney breaks at the roof. The rear escape landing twists away from the wall.',
 'The right-hand house loses two storeys of its front corner. Inside, light fixtures drop and furniture overturns.',
 'Precast ribbons pull loose from the middle floors, exposing the office interiors behind the torn glazing.',
 'The upper corner of the reading hall opens across three floors. Fallen stacks block the aisles.',
 'The base of the clock tower shifts. The upper floors move together above the damaged entry.',
 'Upper balconies and planter boxes break away from the right-hand corner of the apartments.',
 'A section of the upper wall and sawtooth roof fails at one end. Smaller openings lose glass below.',
 'A canopy support folds as the right-hand bays open up. Inside, cabinets fall beside the examination table.',
 'The top of the right-hand house loses a stepped section of sandstone. Compare its neighbors and the exposed room.'
]
references=[
 ('Masonry  /  Christchurch, 2011','Fisher’s Building, Christchurch City Libraries',
  'https://canterburystories.nz/collections/archives/archive1232/eqr/heritage/ccl-cs-67848',
  'Linden and Rye lose upper masonry at one end. The break widens toward the roof, leaving exposed joists and parts of the shopfront or stoop standing.'),
 ('Concrete frames  /  Türkiye, 2023','Kahramanmaraş field study, figure 15',
  'https://link.springer.com/article/10.1007/s10518-023-01843-3#Fig15',
  'Harbor concentrates vertical loss in one intermediate storey. Alder shortens several lower storeys under a tilted upper mass.'),
 ('Pavement  /  Christchurch, 2011','Avondale road damage, photograph',
  'https://upload.wikimedia.org/wikipedia/commons/3/38/Damage_to_roads_-_Avondale.jpg',
  'At the crossing, broken sheets of pavement tip into loose soil. Some pieces overlap and partly cover the exposed utilities.'),
 ('Road settlement  /  Anchorage, 2018','Anchorage Daily News photo report',
  'https://www.adn.com/alaska-news/2018/12/01/at-829-friday-morning-everyone-emerged-from-alaskas-big-earthquake-with-a-story-to-tell/',
  'The approach road drops between higher edges. Lane paint follows the tilted surface and stops at the broken edges.')]
routes=[
 ('Road','Across the break','Follow the lane markings toward the far side of the junction. The central gap exposes a pipe and cables.'),
 ('Pavement','The crossing from above','The breaks cut across painted lanes and the approaches to the pedestrian crossing.'),
 ('Curb','At the curb','Follow the displaced curb slabs and leaning poles. The signals go dark where the ground moves most.'),
 ('Subsidence','South approach','The road surface falls away between patches of intact pavement.'),
 ('Crossing','Opposite approach','Look back toward the junction from the other side of the broken road.')]
public=[('Service','South service court'),('Court','North service court'),('Detail','Linden masonry'),('Plant','Roof equipment'),('Stairs','Service stair'),('Skyline','Skyline')]
doc=canvas.Canvas(str(dest/'review.pdf'),pagesize=(1000,850),pageCompression=1)
doc.setTitle('DisasterWorld   /   Urban earthquake   /   Four blocks')
doc.setAuthor('DisasterWorld')
gallery=[]
seen=set()
def frame(state,view):
    if view.startswith('detail_'):
        return source/(view+'.jpg')
    return source/(STATES[state]+'_'+view+'.jpg')
def text(x,y,s,size=13,color=ink,bold=False,right=False,limit=950):
    face='DWbold' if bold else 'DW'
    size=min(size,size*limit/max(1,pdfmetrics.stringWidth(s,face,size)))
    doc.setFont(face,size)
    doc.setFillColor(colors.HexColor(color))
    (doc.drawRightString if right else doc.drawString)(x,y,s)
def page(section,title,note,h=850):
    global H
    H=h
    doc.setPageSize((1000,H))
    key='p'+str(doc.getPageNumber())
    doc.bookmarkPage(key)
    doc.addOutlineEntry(title,key)
    doc.setFillColor(colors.HexColor(paper))
    doc.rect(0,0,1000,H,fill=1,stroke=0)
    text(30,H-30,'DISASTERWORLD    /    URBAN EARTHQUAKE',12,teal,True)
    text(970,H-30,section.upper(),12,teal,True,True)
    text(30,H-72,title,32,ink,True)
    text(31,H-99,note,14,muted,limit=930)
    doc.setStrokeColor(colors.HexColor('#c4d1cd'))
    doc.line(30,38,970,38)
    text(30,16,f'2 × 2   /   172 m × 172 m       •       Original Blender geometry       •       Visual scenarios       •       Seed {seed}',11,muted)
    text(970,16,'%02d'%doc.getPageNumber(),12,teal,True,True)
def panel(state,view,x,y,w,h,label):
    path=frame(state,view)
    seen.add(path)
    with Image.open(path) as im:
        a,b=im.size
    zoom=min(w/a,h/b)
    iw,ih=a*zoom,b*zoom
    doc.drawImage(str(path),x+(w-iw)/2,y+(h-ih)/2,iw,ih)
    text(x+(w-iw)/2,y+h+7,label,13,clay if state==3 else ink,True,limit=w)
def grid(section,title,note,items,ratio=.7):
    rows=len(items)//2
    h=round(167+rows*(461*ratio+34))
    page(section,title,note,h)
    for i,(state,view,label) in enumerate(items):
        panel(state,view,30+(i%2)*478,H-113-(i//2+1)*(461*ratio+34),462,461*ratio,label)
    doc.showPage()
    gallery.append((section,title,note,items))
def four(section,title,note,view,ratio=.7,site=None):
    grid(section,title,note,[(k,view,labels[k]+('   /   '+GRADES[site.grade(k)] if site else '')) for k in range(4)],ratio)
def pairs(views):
    return [(k,v,t+'   /   '+labels[k]) for v,t in views for k in (0,3)]
four('District   /   01','Four blocks under the same camera','The parcel layout stays fixed. Compare the center crossing, the southwest clinic and the exposed masonry on the south edge.','District',.84)
four('District   /   02','From brownstones to towers','Sixteen sites span two to eighteen floors. All sixteen have exterior and interior damage in the major quake.','Aerial')
page('Guide','How to read the scenarios','Each column describes the building itself. The public space around it can fail independently.',828)
for x,t in zip([34,92,206,495,553,691,828],['Block','Name','Building','Floors','Light','Moderate','Major']):text(x,684,t,13,teal,True)
for i,s in enumerate(sites):
    y=650-32*i
    if i%2==0:
        doc.setFillColor(colors.HexColor('#e6ede9'))
        doc.rect(30,y-9,940,31,stroke=0,fill=1)
    for x,v in zip([34,92,206,495],[s.block,s.name,TYPES[s.index],str(s.levels)]):
        text(x,y,v,13,ink,x==92)
    for k,x in enumerate([553,691,828],1):
        g=s.grade(k)
        text(x,y,GRADES[g],13,clay if g>=3 else muted,g>=3)
text(31,107,'Use the PDF bookmarks to jump to a street view or building.',16,ink,True)
text(31,78,'The grades describe modeled appearance. They have no assigned earthquake magnitude or structural safety rating.',13,muted)
doc.showPage()
for i,(v,title,note) in enumerate(routes):
    if i==1 and all((dest/(s+'-crossing.json')).exists() for s in STATES):
        samples=[json.loads((dest/(s+'-crossing.json')).read_text())['changed_pct'] for s in STATES]
        assert all(a<b for a,b in zip(samples,samples[1:]))
        grid('Ground failure   /   02',title,'Labels show the share of 14,400 ground samples in the central 12 × 12 m that differ from street level by over 10 cm.',
             [(k,v,labels[k]+'   /   '+str(samples[k])+'%') for k in range(4)])
    else:
        four('Ground failure   /   %02d'%(i+1),title,note,v)
four('Street level','At the signals','The camera remains at pedestrian height in all four scenes.','Junction')
alley_pages=[
    ('Collection and loading','The dumpster rolls away from its bay. Cartons and loose refuse spill into the lane.',
     [('Collection','Southwest collection bay'),('Pallets','Northeast loading area')]),
    ('Fire escape landings','Compare the angle of the lower platform with the stairs still attached to the upper floor.',
     [('Landing','Linden landing'),('StairRun','Ember rear stair')]),
    ('Service doors and ladders','A cabinet swings open beside the meter bank. The second view looks up a steel extension ladder.',
     [('Meters','Linden service entrance'),('Ladder','Forma access ladder')]),
    ('Along the alley','The upper gallery overlooks the service yard. Follow the overhead cables across the lane below.',
     [('Gallery','Harbor gallery'),('Lane','Northwest alley')])]
assert set(ALLEY_VIEWS)=={v for _,_,views in alley_pages for v,_ in views}
for i,(title,note,views) in enumerate(alley_pages,1):
    grid(f'Service alleys   /   {i:02}',title,note,pairs(views))
for i in (0,2,4):
    grid('Public realm',' / '.join(t for _,t in public[i:i+2]),'Left shows the intact district. Right shows the same camera in the major scenario.',pairs(public[i:i+2]))
for b in ['SW','SE','NW','NE']:
    here=[s for s in sites if s.block==b]
    grid('District   /   '+b,b+' block','   /   '.join(s.name+'  ·  '+TYPES[s.index] for s in here),pairs([('Block'+b,'Overview')]),.84)
    for s in here:
        n=s.name
        four(b+'   /   '+str(s.width)+' m wide   /   '+str(s.levels)+' floors',n+'   /   '+TYPES[s.index],notes[s.index],n+'-front',1.19 if s.index in (1,11) else .88 if s.index in (9,3) else .7,s)
        grid(b+'   /   '+GRADES[s.grade(3)],n+'   /   Roof and rooms','The cameras follow the floor. Compare the roof equipment, furniture and loose contents in each pair.',
             pairs([(n+'-roof','Rear and roof'),(n+'-room1','Interior 01'),(n+'-room2','Interior 02')]))
grid('Atlas   /   Details','Between the library stacks',
     'The overturned cases expose their shelves. Loose volumes and detached covers spread into the former walkway.',
     pairs([('Atlas-Aisle','Upper aisle'),('Atlas-Desk','Behind the reading table')]))
grid('Towers   /   Details','Two tower failures',
     'Compare the missing glass and fins at Meridian with the shortened entrance storey at Pearl.',
     pairs([('Meridian-Wall','Meridian   /   Curtain wall'),('Pearl-Entry','Pearl   /   Street entrance')]))
grid('Major   /   Details','Fractures at close range',
     'Follow the broken edges from the material still in place to the fragments below.',
     [(3,'detail_Linden','Linden   /   Exposed timber joists'),
      (3,'detail_Alder','Alder   /   Broken floor plates'),
      (3,'detail_Forma','Forma   /   Buckled brace and glazing'),
      (3,'detail_Crossing','Crossing   /   Pavement and utilities')],535/880)
page('Visual evidence','What the photographs changed','The images at left are Blender renders. Select a source title to open the original photograph or field report.',808)
for i,(t,link,url,note) in enumerate(references):
    y=666-136*i
    view=['Detail','Alder-front','Road','Subsidence'][i]
    doc.drawImage(str(frame(3,view)),30,y-89,166,116,preserveAspectRatio=True)
    text(219,y+2,t,19,ink,True)
    text(219,y-24,'Source   /   '+link,14,teal,True)
    doc.linkURL(url,(219,y-29,810,y-9),relative=0)
    for j,line in enumerate(textwrap.wrap(note,width=95)):
        text(219,y-49-j*19,line,14,muted,limit=736)
text(30,112,'Scale and limits',16,ink,True)
text(30,86,'Street density comes from the project’s Portland OpenStreetMap sample. The blocks use a rounded 80 m pitch. The sites are fictional.',13,muted)
text(30,61,'© OpenStreetMap contributors   /   ODbL     •     This is a visual study. Debris placement and support failures are procedural.',13,teal)
doc.linkURL('https://www.openstreetmap.org/copyright',(30,56,319,77))
doc.showPage()
doc.save()
assert len(seen)==224+2*len(ALLEY_VIEWS),len(seen)
# A separate, script-free overview. Every thumbnail is embedded in the markup.
header="""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>DisasterWorld | Urban earthquake</title>
<style>
body{font:16px/1.55 system-ui,sans-serif;color:#152d33;background:#f9f8f4;max-width:920px;margin:auto;padding:5vw}
h1,h2,p{margin:0 0 .5em}h1{font-size:clamp(30px,5vw,52px);line-height:1.12}
article{border-top:1px solid #c4d1cd;margin-top:2em;padding-top:1em}
small,a{color:#006c65;font-weight:650}small{letter-spacing:.08em;text-transform:uppercase}
nav{line-height:2.2}nav a{display:inline-block;margin-right:1em}
section{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:16px}
figure{margin:0}img{display:block;width:100%;max-height:405px;object-fit:contain}
figcaption{font-size:14px;font-weight:600;margin:.4em 0}
@media(max-width:590px){section{grid-template-columns:1fr}}
</style>
<body id="start"><small>DisasterWorld &nbsp; / &nbsp; Urban earthquake</small>
<h1>Four city blocks, four scenarios</h1><p>Compare the same locations at each stage. Each building has its own damage grade. All views are rendered in Blender.</p>
"""
header+=f'<p><small>Damage seed {seed}</small></p>'
nav=[]
parts=[]
for i,(section,title,note,items) in enumerate(gallery):
    if i in (0,2,7) or section.startswith(('Service alleys','Atlas   /   Details','Towers   /   Details')) or (section.startswith('District   /   ') and len(items)==2) or items[0][1].endswith('-front'):
        nav.append(f'<a href="#v{i}">{html.escape(title.split("   /")[0])}</a>')
    if items[0][1].startswith('detail_'):
        nav.insert(0,f'<a href="#v{i}">Fracture close-ups</a>')
    parts.append(f'<article id="v{i}"><small>{html.escape(section)}</small><h2>{html.escape(title)}</h2><p>{html.escape(note)}</p><section>')
    for state,v,label in items:
        with Image.open(frame(state,v)) as im:
            im.thumbnail((650,410) if v.startswith('detail_') else (312,330),Image.Resampling.LANCZOS)
            buf=io.BytesIO()
            im.save(buf,'JPEG',quality=62,optimize=True)
            data=base64.b64encode(buf.getvalue()).decode()
            parts.append(f'<figure><figcaption>{html.escape(label)}</figcaption><img alt="{v} {label}" src="data:image/jpeg;base64,{data}"></figure>')
    parts.append('</section><a href="#start">Back to index</a></article>')
(dest/'review.html').write_text(header+'<nav>'+''.join(nav)+'</nav>'+''.join(parts)+'</body></html>',encoding='utf-8')

# Native renders on a single sheet for quick inspection without a PDF reader.
sheet=Image.new('RGB',(1420,2590),paper)
d=ImageDraw.Draw(sheet)
def title(x,y,t,size=24,color=ink):
    d.text((x,y),t,fill=color,font=ImageFont.truetype(str(fonts/'VeraBd.ttf'),size))
title(24,15,f'DISASTERWORLD    /    URBAN EARTHQUAKE    /    SEED {seed}',24,teal)
for i,(view,tag,stages) in enumerate([('Road','Crossing',(0,1)),('Road','Crossing',(2,3)),('Linden-front','Linden   /   Brick corner',(0,3)),('Alder-front','Alder   /   Clinic',(0,3)),('Aerial','District',(0,3))]):
    y=67+i*504
    for k,x in zip(stages,(24,720)):
        title(x,y,tag+'   /   '+labels[k],24,clay if k==3 else ink)
        with Image.open(frame(k,view)) as im:
            im.thumbnail((674,455),Image.Resampling.LANCZOS)
            sheet.paste(im,(x+(674-im.width)//2,y+38))
sheet.save(dest/'comparison.jpg',quality=89,optimize=True)
# Keep the close-ups at their native resolution for standalone viewing.
sheet=Image.new('RGB',(1832,1250),paper)
d=ImageDraw.Draw(sheet)
title(24,16,f'DISASTERWORLD    /    MAJOR EARTHQUAKE    /    SEED {seed}',24,teal)
for i,(state,v,label) in enumerate(gallery[-1][3]):
    x=24+(i%2)*904
    y=68+(i//2)*586
    title(x,y,label,24)
    with Image.open(frame(state,v)) as im:
        sheet.paste(im,(x,y+37))
sheet.save(dest/'fractures.jpg',quality=93,optimize=True)
def matched_sheet(filename,heading,rows):
    global sheet,d
    sheet=Image.new('RGB',(1638,76+len(rows)*620),paper)
    d=ImageDraw.Draw(sheet)
    title(24,18,heading,26,teal)
    for i,(view,name) in enumerate(rows):
        y=74+620*i
        for stage,x in ((0,24),(3,832)):
            title(x,y,name+'   /   '+labels[stage],23,clay if stage==3 else ink)
            with Image.open(frame(stage,view)) as im:
                im.thumbnail((782,548),Image.Resampling.LANCZOS)
                sheet.paste(im,(x+(782-im.width)//2,y+38+(548-im.height)//2))
    sheet.save(dest/filename,quality=93,optimize=True)

matched_sheet('library.jpg','ATLAS    /    PUBLIC LIBRARY',
              [('Atlas-front','Street façade'),('Atlas-room1','Reading room'),('Atlas-room2','Upper stacks'),('Atlas-Aisle','Blocked aisle')])
matched_sheet('alleys.jpg','SERVICE ALLEYS    /    REAR ELEVATIONS',
              [('Collection','Dumpster and loading bay'),('Landing','Fire escape'),('Meters','Service entrance')])

# Compact index for surveying the major damage without paging through lighter states.
doc=canvas.Canvas(str(dest/'buildings.pdf'),pagesize=(1000,1218),pageCompression=1)
doc.setTitle('DisasterWorld   /   All sixteen buildings after the major quake')
doc.setAuthor('DisasterWorld')
for block,name in (('SW','Southwest'),('SE','Southeast'),('NW','Northwest'),('NE','Northeast')):
    page('Major earthquake   /   '+block,name+' block','Street façade at left. The next two views show different rooms in the same building.',1218)
    for row,site in enumerate(s for s in sites if s.block==block):
        y=H-367-row*264
        text(30,y+220,site.name,17,ink,True)
        text(970,y+220,TYPES[site.index].upper(),12,teal,True,True)
        for col,view in enumerate(('front','room1','room2')):
            doc.drawImage(str(frame(3,site.name+'-'+view)),30+col*317,y,306,211,preserveAspectRatio=True)
    doc.showPage()
doc.save()
print('Review complete',len(seen),'views')
