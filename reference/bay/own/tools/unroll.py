from poly import *; import json, sys
from PIL import Image
R=json.load(open('rcar.json'))
def strip(ph,path,i0,i1,D,out,half=16,k=8):
    """the pipe unrolled: photo sampled across the pipe, +-half mm, so its real width can be read off"""
    P=fine(np.array(path,float)[i0:i1],1.0); im=np.asarray(Image.open(f'ph/{ph}.jpg').convert('RGB')).astype(float); q=proj(ph,P); T=np.gradient(P,axis=0); T/=np.linalg.norm(T,axis=1)[:,None]; rows=[]
    s=np.linspace(-half,half,2*half*k+1); o0,_=ray(ph,*q[0],Sm); o0=np.array(o0,float)
    for p,t in zip(P,T):
        d=p-o0; d/=np.linalg.norm(d); n=np.cross(d,t); n/=np.linalg.norm(n); a,b=proj(ph,np.array([p-n*half,p+n*half])); u=a[0]+(b[0]-a[0])*(s+half)/(2*half); v=a[1]+(b[1]-a[1])*(s+half)/(2*half); u=np.clip(u,0,im.shape[1]-2); v=np.clip(v,0,im.shape[0]-2); iu,iv=u.astype(int),v.astype(int); fu,fv=(u-iu)[:,None],(v-iv)[:,None]; rows.append(im[iv,iu]*(1-fu)*(1-fv)+im[iv,iu+1]*fu*(1-fv)+im[iv+1,iu]*(1-fu)*fv+im[iv+1,iu+1]*fu*fv)
    A=np.array(rows); A=255*(A/255)**.5; A=np.repeat(A,3,axis=0)
    for m in range(-half,half+1,2): A[:, (m+half)*k]=(255,0,0) if m==0 else ((0,190,190) if abs(m)!=round(D/2) else (0,220,0))
    Image.fromarray(A.astype(np.uint8)).save(out); print(ph,out,A.shape,'px/mm',round(float(np.linalg.norm(proj(ph,np.array([P[len(P)//2]+[0,0,0],P[len(P)//2]+[0,1,0]]))[1]-proj(ph,P[len(P)//2][None])[0])),2))
if __name__=='__main__':
    for n,ph in (('ac.pipe_drop','p08'),('ac.pipe_drop','p14'),('ac.pipe_evap','p08'),('ac.pipe_evap','p14')):
        p=R[n]['path']; print(n,'D',R[n]['D'],len(p),np.round(p).astype(int).tolist()[::2]); strip(ph,p,1,len(p)-1,R[n]['D'],'S/st_%s_%s.png'%(n[-4:],ph))
