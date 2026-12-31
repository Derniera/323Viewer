"""ovl.tube(name, pts, D, [(photo,x0,y0,x1,y1),...], w): draws the outline of a tube (car frame) onto photo crops -> S/<name>.jpg"""
import sys; sys.path.insert(0,'/tmp/claude-1000/s/059416708637/scratchpad/bay'); sys.path.insert(0,'/home/Derniera/Mazda/Model/cad')
from pj import *; import numpy as np; from PIL import Image, ImageDraw
from core import spline
W='/tmp/claude-1000/s/059416708637/scratchpad/bay/'
def tube(name, tubes, crops, w=800):
    ims=[]
    for ph,x0,y0,x1,y1 in crops:
        ph=f'p{int(ph):02d}'; im=Image.open(W+'ph/'+ph+'.jpg').convert('RGB'); k=w/(x1-x0); c=im.crop((x0,y0,x1,y1)).resize((w,int((y1-y0)*k)),Image.LANCZOS); d=ImageDraw.Draw(c)
        for col,(pts,D) in zip(('#00ffff','#ffff00','#ff00ff','#00ff00','#ff8800','#8888ff')*4,tubes):
            C=np.array(spline([tuple(map(float,p)) for p in pts],8)) if len(pts)>2 else np.array(pts,float); q=proj(ph,C); t=np.gradient(q,axis=0); t/=np.linalg.norm(t,axis=1)[:,None]+1e-9; n=np.c_[-t[:,1],t[:,0]]
            # radius in pixels: project points offset by D/2 across the view
            r=np.zeros(len(C)); 
            for a in np.eye(3): r=np.maximum(r,np.linalg.norm(proj(ph,C+a*D/2)-q,axis=1))
            f=lambda v: [((a-x0)*k,(b-y0)*k) for a,b in v]
            d.line(f(q),fill=col,width=1); d.line(f(q+n*r[:,None]),fill=col,width=1); d.line(f(q-n*r[:,None]),fill=col,width=1)
            for a,b in f(q[::8]): d.ellipse([a-2,b-2,a+2,b+2],outline=col)
        d.text((4,4),ph,fill='#ff0000'); ims.append(c)
    H=max(i.size[1] for i in ims); o=Image.new('RGB',(sum(i.size[0]+4 for i in ims),H)); x=0
    for i in ims: o.paste(i,(x,0)); x+=i.size[0]+4
    o.save(W+f'S/{name}.jpg',quality=90); print(o.size)
