"""course.py out photo x0 y0 x1 y1 width gamma id : enlarged photo with the whole course of a line (also where parts hide it), every point numbered"""
import sys,json,numpy as np; W='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; sys.path.insert(0,W); from tube import proj; from PIL import Image, ImageDraw
out,ph,x0,y0,x1,y1,w=sys.argv[1],f'p{int(sys.argv[2]):02d}',*map(int,sys.argv[3:8]); g=float(sys.argv[8]); a=Image.open(W+f'ph/{ph}.jpg').convert('RGB').crop((x0,y0,x1,y1)); k=w/(x1-x0); a=a.resize((w,int(a.height*k)),Image.LANCZOS).point(lambda v:int(255*(v/255)**g)); b=a.copy(); d=ImageDraw.Draw(b); R=json.load(open('/home/Derniera/Mazda/Model/reference/routes.json'))
for i in sys.argv[9:]:
    P=np.array(R[i]['path'],float); q=(np.asarray(proj(ph,P))-[x0,y0])*k; d.line([tuple(v) for v in q],fill=(255,60,60),width=1)
    for j in range(0,len(P),4): d.ellipse((q[j][0]-2,q[j][1]-2,q[j][0]+2,q[j][1]+2),outline=(80,255,80)); d.text((q[j][0]+4,q[j][1]-5),str(j),fill=(255,255,0))
o=Image.new('RGB',(2*w+6,a.height)); o.paste(a,(0,0)); o.paste(b,(w+6,0)); o.save(W+out,quality=90); print(o.size)
