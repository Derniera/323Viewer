"""vis.py out.jpg photo x0 y0 x1 y1 scale [prefix ...] : over the photo only those stretches of the model's hoses and looms that the camera would see in the model.
Every thick line must lie on a real hose; if it does not, the course is wrong.  Accessories that only the car has (strut brace, others) may hide lines."""
import sys, json, colorsys, pickle; W='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; sys.path.insert(0,W); from circ import *; import geo
from fr import C as CAM; from embreex import rtcore_scene as rs; from embreex.mesh_construction import TriangleMesh; from PIL import Image, ImageDraw, ImageFont
out,ph,x0,y0,x1,y1,k=sys.argv[1],f'p{int(sys.argv[2]):02d}',*map(int,sys.argv[3:7]),float(sys.argv[7]); pre=tuple(sys.argv[8:]) or ('',)
Z=np.load(W+'scene.npz'); T=Z['T']; sc=rs.EmbreeScene(); TriangleMesh(sc,T); R=json.load(open(W+'rcar.json')); o=np.array(ray(ph,100,100,Sm)[0],float)
im=Image.open(W+f'ph/{ph}.jpg').convert('RGB').crop((x0,y0,x1,y1)).resize((int((x1-x0)*k),int((y1-y0)*k)),Image.LANCZOS); d=ImageDraw.Draw(im); F=ImageFont.load_default(14); n=0; rep=[]
def dense(p,st=3.): p=np.array(p,float); s=np.r_[0,np.cumsum(np.linalg.norm(np.diff(p,axis=0),axis=1))]; t=np.linspace(0,s[-1],max(2,int(s[-1]/st))); return np.c_[[np.interp(t,s,p[:,i]) for i in range(3)]].T
for r,v in sorted(R.items()):
    if not r.startswith(pre): continue
    P=dense(v['path']); 
    if P[:,0].min()<-700: continue
    dr=P-o; L=np.linalg.norm(dr,axis=1); q=sc.run(np.broadcast_to(o,dr.shape).astype(np.float32).copy(),(dr/L[:,None]).astype(np.float32),output=1); see=q['tfar']>L-v['D']/2-3.5
    u=(np.asarray(proj(ph,P))-[x0,y0])*k; inn=(u[:,0]>0)&(u[:,0]<im.width)&(u[:,1]>0)&(u[:,1]<im.height); see&=inn&(q['primID']>=0)
    if see.sum()<4: continue
    c=tuple(int(255*x) for x in colorsys.hsv_to_rgb((n*.381)%1,.95,1)); n+=1
    for i in range(len(u)-1):
        if see[i] and see[i+1]: d.line([tuple(u[i]),tuple(u[i+1])],fill=(0,0,0),width=6)
    for i in range(len(u)-1):
        if see[i] and see[i+1]: d.line([tuple(u[i]),tuple(u[i+1])],fill=c,width=4)
    j=np.where(see)[0]; j=j[len(j)//2]; d.text((min(u[j,0]+6,im.width-110),u[j,1]-8),r.replace('ele.harness','h'),fill=c,font=F,stroke_width=2,stroke_fill=(0,0,0)); rep.append(f'{r}:{int(see.sum()*3)}')
im.save(out,quality=88); print(ph,im.size,' '.join(rep))
