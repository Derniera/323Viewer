"""sec2.py out axis value u0 u1 v0 v1 : section through ALL parts (outer body too) straight from the build, tyre in rest and extreme position"""
import sys, json, os, numpy as np; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad'); O=os.getcwd(); os.chdir('/home/Derniera/Mazda/Model/cad'); import poses as Q
from PIL import Image, ImageDraw
out,ax,val,u0,u1,v0,v1=sys.argv[1],sys.argv[2],*map(float,sys.argv[3:8]); Q.J.update(json.load(open(O+'/poses_t.json'))); Q.prep(); k='xyz'.index(ax); ua,va=[(1,2),(0,2),(0,1)][k]; n=0; Z=1500/(u1-u0); im=Image.new('RGB',(1500,int((v1-v0)*Z)),(255,255,255)); dr=ImageDraw.Draw(im); pt=lambda p:((p[0]-u0)*Z,(v1-p[1])*Z)
def seg(w,t):
    d=w[:,k]-val; T=t[(d[t].min(1)<0)&(d[t].max(1)>0)]; S=[]
    for a,b,c in T:
        p=[]
        for i,j in ((a,b),(b,c),(c,a)):
            if d[i]*d[j]<0: s=d[i]/(d[i]-d[j]); p.append(w[i]+s*(w[j]-w[i]))
        if len(p)==2: S.append((p[0][[ua,va]],p[1][[ua,va]]))
    return S
PAL=[(200,30,30),(30,110,200),(20,140,60),(190,110,0),(130,40,170),(0,140,150),(120,90,60),(220,60,150),(90,90,90),(70,70,200)]; col={}; L=[]
for x in range(int(np.ceil(u0/20)*20),int(u1)+1,20): dr.line((pt((x,v0)),pt((x,v1))),fill=(228,228,228)); dr.text((pt((x,v1))[0]+2,2),str(x),fill=(120,120,120))
for y in range(int(np.ceil(v0/20)*20),int(v1)+1,20): dr.line((pt((u0,y)),pt((u1,y))),fill=(228,228,228)); dr.text((2,pt((u0,y))[1]+2),str(y),fill=(120,120,120))
for q in Q.P:
    lo,hi=q['w'].min(0),q['w'].max(0)
    if lo[k]>val or hi[k]<val or lo[ua]>u1 or hi[ua]<u0 or lo[va]>v1 or hi[va]<v0: continue
    S=[s for s in seg(q['w'],q['t']) if u0<=s[0][0]<=u1 and v0<=s[0][1]<=v1]
    if not S: continue
    c=col.setdefault(q['id'],PAL[len(col)%len(PAL)])
    for s in S: dr.line((pt(s[0]),pt(s[1])),fill=c,width=3)
    m=S[len(S)//2][0]; L.append((pt(m),q['id'],c))
for nm,c in (('st+1.00_q45',(255,0,0)),('st-1.00_q45',(0,0,255))):
    G=Q.mats(Q.J[nm]); i=[i for i,p in enumerate(Q.P) if p['id']=='whl.tyre.FR'][0]
    for s in seg(Q.at(i,G),Q.P[i]['t']): dr.line((pt(s[0]),pt(s[1])),fill=c,width=1)
for m,n,c in L: dr.rectangle((m[0],m[1]-2,m[0]+6*len(n)+4,m[1]+11),fill=(255,255,255)); dr.text((m[0]+2,m[1]-2),n,fill=c)
im.save(O+'/'+out); print('ok',im.size)
