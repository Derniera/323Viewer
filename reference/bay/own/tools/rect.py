# rectified views of the firewall patch behind the intake (planes parallel to the firewall at several distances)
from tube import *; import sys; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad'); import layout as L, numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import map_coordinates
Y=np.arange(-95,85,.2); Z=np.arange(385,482,.2); nx=1.  # y to the left of the car: image left = right side of the car
yy,zz=np.meshgrid(Y,Z[::-1]); rows=[]
IM={ph:np.asarray(Image.open(f'ph/{ph}.jpg').convert('RGB')).astype(float) for ph in ('p14','p13','p05','p06')}
for d in (32,52,72):
    r=[]
    for ph in ('p14','p13','p05','p06'):
        x=np.array([float(L.fw(z)) for z in zz[:,0]])[:,None]+d
        pts=np.stack([np.broadcast_to(x,yy.shape),yy,zz],-1).reshape(-1,3); uv=proj(ph,pts); im=IM[ph]
        s=np.stack([map_coordinates(im[...,c],[uv[:,1]-.5,uv[:,0]-.5],order=1,cval=0).reshape(yy.shape) for c in range(3)],-1); lo,hi=np.percentile(s[s.sum(-1)>0],(1,98.5)); s=255*np.clip((s-lo)/(hi-lo),0,1)**.8
        o=Image.fromarray(s.astype(np.uint8)); D=ImageDraw.Draw(o)
        for q in range(-80,81,20): D.line([((q-Y[0])/.2,0),((q-Y[0])/.2,8)],fill=(255,255,0)); D.text(((q-Y[0])/.2+2,0),str(q),fill=(255,255,0))
        for q in range(400,481,20): D.line([(0,(Z[-1]-q)/.2),(8,(Z[-1]-q)/.2)],fill=(0,255,255)); D.text((10,(Z[-1]-q)/.2-6),str(q),fill=(0,255,255))
        D.text((400,o.height-14),f'{ph} d={d}',fill=(255,80,80)); r.append(np.asarray(o))
    rows.append(np.hstack(r[:2])); rows.append(np.hstack(r[2:]))
Image.fromarray(np.vstack(rows[2:4])).save('S/rect52.png'); Image.fromarray(np.vstack(rows[4:6])).save('S/rect72.png'); print(rows[0].shape)
