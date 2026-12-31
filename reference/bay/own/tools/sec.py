"""sec.py axis value u0 u1 v0 v1 out : section through the scene (axis x|y|z), parts coloured and named"""
import sys, numpy as np; sys.path.insert(0,'/tmp/claude-1000/s/059416708637/scratchpad/bay'); from near import load; from PIL import Image, ImageDraw
ax='xyz'.index(sys.argv[1]); val,u0,u1,v0,v1=map(float,sys.argv[2:7]); T,I,N=load(); a,b=[k for k in range(3) if k!=ax]; s=T[:,:,ax]-val; m=(s.min(1)<0)&(s.max(1)>0)&(T[:,:,a].max(1)>u0)&(T[:,:,a].min(1)<u1)&(T[:,:,b].max(1)>v0)&(T[:,:,b].min(1)<v1); T=T[m]; s=s[m]; I=I[m]
k=min(1300/(u1-u0),900/(v1-v0)); W,H=int((u1-u0)*k),int((v1-v0)*k); im=Image.new('RGB',(W,H),(255,255,255)); d=ImageDraw.Draw(im); rng=np.random.default_rng(3); col={}; pos={}
for t,q,i in zip(T,s,I):
    p=[]
    for j in range(3):
        e=(j+1)%3
        if (q[j]<0)!=(q[e]<0): f=q[j]/(q[j]-q[e]); w=t[j]+(t[e]-t[j])*f; p.append(((w[a]-u0)*k,(v1-w[b])*k))
    if len(p)==2:
        n=N[i]; c=col.setdefault(n,tuple(int(x) for x in rng.integers(0,190,3))); d.line(p,fill=c,width=2); pos.setdefault(n,[]).append(p[0])
g=20 if u1-u0<400 else 50
for x in range(int(np.ceil(u0/g)*g),int(u1)+1,g): d.line(((x-u0)*k,0,(x-u0)*k,H),fill=(225,225,225)); d.text(((x-u0)*k+2,2),str(x),fill=(120,120,120))
for z in range(int(np.ceil(v0/g)*g),int(v1)+1,g): d.line((0,(v1-z)*k,W,(v1-z)*k),fill=(225,225,225)); d.text((2,(v1-z)*k+2),str(z),fill=(120,120,120))
for n,p in pos.items():
    p=np.array(p); q=p[(p[:,0]>4)&(p[:,0]<W-60)&(p[:,1]>4)&(p[:,1]<H-14)]
    if len(q): j=int(np.argmin(np.linalg.norm(q-q.mean(0),axis=1))); d.text(tuple(q[j]+3),n,fill=col[n])
im.save(sys.argv[7]); print(im.size,len(pos))
