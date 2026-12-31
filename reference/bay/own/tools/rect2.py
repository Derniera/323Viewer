from tube import *; import sys; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad'); import layout as L, numpy as np
from PIL import Image, ImageDraw
from scipy.ndimage import map_coordinates, gaussian_filter
Y=np.arange(-130,70,.22); Z=np.arange(335,432,.22); yy,zz=np.meshgrid(Y,Z[::-1]); rows=[]
for d in (15,):
    r=[]
    for ph in ('p14','p13','p05','p08'):
        im=np.asarray(Image.open(f'ph/{ph}.jpg').convert('L')).astype(float); x=np.array([float(L.fw(z)) for z in zz[:,0]])[:,None]+d
        uv=proj(ph,np.stack([np.broadcast_to(x,yy.shape),yy,zz],-1).reshape(-1,3)); s=map_coordinates(im,[uv[:,1]-.5,uv[:,0]-.5],order=1,cval=0).reshape(yy.shape); s=np.log(s+6)
        m=gaussian_filter(s,45); v=np.sqrt(gaussian_filter((s-m)**2,45))+.06; s=np.clip(128+60*(gaussian_filter(s,1.2)-m)/v,0,255)
        o=Image.fromarray(s.astype(np.uint8)).convert('RGB'); D=ImageDraw.Draw(o)
        for q in range(-120,61,20): D.line([((q-Y[0])/.22,0),((q-Y[0])/.22,8)],fill=(255,255,0)); D.text(((q-Y[0])/.22+2,0),str(q),fill=(255,255,0))
        for q in range(340,431,20): D.line([(0,(Z[-1]-q)/.22),(8,(Z[-1]-q)/.22)],fill=(0,255,255)); D.text((10,(Z[-1]-q)/.22-6),str(q),fill=(0,255,255))
        D.text((420,o.height-14),f'{ph} d={d}',fill=(255,80,80)); r.append(np.asarray(o))
    rows+= [np.hstack(r[:2]),np.hstack(r[2:])]
Image.fromarray(np.vstack(rows)).save('S/rect15.png'); print(np.vstack(rows).shape)
