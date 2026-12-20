from pathlib import Path
from reportlab.pdfgen.canvas import Canvas
from reportlab.lib.colors import HexColor
from PIL import Image
from pypdf import PdfReader
import sys
base=Path(sys.argv[1] if len(sys.argv)>1 else 'results')
pages=[
('The school entrance across two floors',
 'Three lower bays and two upper bays open into rooms. Ten more show cracking. The canopy drops toward the crossing and debris stops short of the far parking row.',
 'school','Suburban 03   /   S03-0001'),
('From the upper floor to the curb',
 'The opening above the bakery lines up with the brick pile and damaged street furniture below. The next storefront retains its glazing.',
 'fall','Urban 03   /   B0530'),
('A bicycle in the fall path',
 'The bicycle lies on its side at the edge of the debris. Its footprint overlaps the fall path from the damaged wall above the awning.',
 'cycle','Urban 03   /   B0530'),
('Two cars beside one collapse',
 'The strongest individual debris band overlaps 46% of the green car and 16% of the blue car. The nearer car takes the heavier hit.',
 'car','Urban 03   /   B0530'),
('Impact at the rear quarter',
 'Viewed from the opposite end, the roof buckles toward the rear glass. The front of the vehicle remains outside the main impact area.',
 'tail','Urban 03   /   B0530'),
('A failed garage opening',
 'A section of the upper wall and the garage edge give way. The two vehicles have different amounts of overhead damage.',
 'duplex','Suburban 03   /   Duplex'),
('A breach over the front walk',
 'The upper wall opens above the entrance. The porch roof tips onto its supports and debris collects along the path.',
 'colonial','Suburban 03   /   Detached house')]
file=base/'damage-review.pdf'
c=Canvas(str(file),pagesize=(1320,605),pageCompression=1)
c.setTitle('DisasterWorld | Earthquake damage')
c.setAuthor('DisasterWorld')
def label(x,y,t,n,colour='#172D30',bold=False):
    font='Helvetica-Bold' if bold else 'Helvetica'
    assert c.stringWidth(t,font,n)<1320-x-20
    c.setFont(font,n)
    c.setFillColor(HexColor(colour))
    c.drawString(x,y,t)
for num,(title,note,key,caption) in enumerate(pages,1):
    c.setFillColor(HexColor('#F8F8F3'))
    c.rect(0,0,1320,605,fill=1,stroke=0)
    label(32,573,'DISASTERWORLD     /     EARTHQUAKE   •   LEVEL 3',12,'#2A615A',True)
    label(1050,573,'BLENDER 4.5    /    CYCLES',11,'#2A615A',True)
    label(1226,573,f'{num:02}    /    {len(pages)}',12,'#2A615A',True)
    label(32,527,title,32,bold=True)
    label(32,496,note,15)
    for x,state in ((32,"intact"),(668,"major")):
        cap=caption+"    /    "+("Intact" if x==32 else "Major damage")
        path=(base/'suburban/photos'/f'suburban-03-{state}-{key}.jpg' if caption.startswith('Suburban') else base/'city/photos'/f'{state}-{key}.jpg')
        with Image.open(path) as im:assert abs(im.width/im.height-1.5)<.01
        c.drawImage(str(path),x,57,620,620/1.5)
        label(x,29,cap,14,'#234A46',True)
    c.showPage()
c.save()
doc=PdfReader(file)
assert len(doc.pages)==len(pages)
for p in doc.pages:
    assert len(p.images)==2
    for image in p.images:image.image.load()
print('Verified',len(doc.pages),'pages')
