"""hit.py axis u v [prefix]: where a line parallel to an axis meets the parts.  hit.py y  x z ; hit.py z  x y ; hit.py x  y z"""
import sys, pickle, numpy as np
W='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; Z=np.load(W+'scene.npz'); T=Z['T'].astype(float); I=Z['I']; N=pickle.load(open(W+'scene.pkl','rb'))
def hits(ax,u,v,pre=''):
    k='xyz'.index(ax); o=[i for i in range(3) if i!=k]; P=T[:,:,o]; q=np.array([u,v]); a,b,c=P[:,0]-q,P[:,1]-q,P[:,2]-q; x=lambda m,n: m[:,0]*n[:,1]-m[:,1]*n[:,0]; s1,s2,s3=x(a,b),x(b,c),x(c,a); m=((s1>=0)&(s2>=0)&(s3>=0))|((s1<=0)&(s2<=0)&(s3<=0)); m&=np.abs(s1+s2+s3)>1e-9; A=s1+s2+s3; w=(s2[m]*T[m,0,k]+s3[m]*T[m,1,k]+s1[m]*T[m,2,k])/A[m]; r=sorted(set((round(float(t),1),N[i]) for t,i in zip(w,I[m]) if N[i].startswith(tuple(pre.split(','))))); return r
if __name__=='__main__':
    ax=sys.argv[1]; nums=[float(t) for t in sys.argv[2].split(',')]; pre=sys.argv[3] if len(sys.argv)>3 else ''
    for i in range(0,len(nums),2): print(nums[i:i+2],hits(ax,nums[i],nums[i+1],pre))
