"""cut.py name H ph,x0,y0,x1,y1 ...  -> S/name.jpg with grid + S/name.json (tile geometry), read positions directly in the composite"""
import sys, json; from PIL import Image, ImageDraw, ImageFont, ImageEnhance
name=sys.argv[1]; H=int(sys.argv[2]); W0=1990; T=[]; x=y=0; g=50
for a in sys.argv[3:]:
    ph,x0,y0,x1,y1=map(int,a.split(',')); k=H/(y1-y0); w=int((x1-x0)*k)
    if x+w>W0 and x>0: x=0; y+=H+6
    T.append(dict(ph=f'p{ph:02d}',x0=x0,y0=y0,x1=x1,y1=y1,k=k,X=x,Y=y,w=w,h=H)); x+=w+6
W=Image.new('RGB',(max(t['X']+t['w'] for t in T),y+H),'white'); d=ImageDraw.Draw(W)
for t in T:
    im=Image.open(f"ph/{t['ph']}.jpg").convert('RGB').crop((t['x0'],t['y0'],t['x1'],t['y1'])).resize((t['w'],t['h']),Image.LANCZOS)
    W.paste(im,(t['X'],t['Y']))
    # ruler of the composite itself every 100 px
for X in range(0,W.width,100): d.line((X,0,X,W.height),fill=(0,170,170)); [d.text((X+2,Y+1),str(X),fill=(255,255,0)) for Y in range(0,W.height,max(H//2,200))]
for Y in range(0,W.height,100): d.line((0,Y,W.width,Y),fill=(0,170,170)); [d.text((X+2,Y+1),str(Y),fill=(255,140,0)) for X in range(0,W.width,400)]
for t in T: d.text((t['X']+4,t['Y']+H-13),t['ph'],fill=(255,0,0))
W.save(f'S/{name}.jpg',quality=90); json.dump(T,open(f'S/{name}.json','w')); print(W.size,[(t['ph'],round(t['k'],3)) for t in T])
