"""quick.py module ... : rebuilds only these modules and puts them into the present scene (all other parts stay as they were)"""
import sys, os, pickle, numpy as np; W='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; sys.path.insert(0,W); sys.path.insert(0,'/home/Derniera/Mazda/Model/cad'); os.chdir('/home/Derniera/Mazda/Model/cad')
import asm, fasteners; from view import col
if __name__=='__main__':
    Z=np.load(W+'scene.npz'); T,C,I=Z['T'],Z['C'],Z['I']; N=pickle.load(open(W+'scene.pkl','rb')); newT=[];newC=[];newI=[]; ids=set(); add=[]
    for m in sys.argv[1:]:
        asm.run(m); q=pickle.load(open(os.path.join(asm.B,m+'.pkl'),'rb'))
        for p in q['parts']:
            ids.add(p['id'])
            if p.get('mot') in ('hood','boot','doorF','doorR','stay'): continue
            n=len(N)+len(add); add.append(p['id']); F=p['at']; det=np.linalg.det(F[:3,:3])
            for v,t,mat,*_ in q['geo'][p['geo']]:
                w=v@F[:3,:3].T+F[:3,3]; t=np.asarray(t); t=t if det>0 else t[:,::-1]
                if w[:,0].min()<-900: continue
                newT.append(w[t]); newC.append(np.tile(col(mat,p['id']),(len(t),1))); newI.append(np.full(len(t),n))
    bad=np.array([n in ids for n in N]+[False]*len(add)); k=~bad[I]; T=np.vstack([T[k],*newT]).astype(np.float32); C=np.vstack([C[k],*newC]).astype(np.float32); I=np.concatenate([I[k],*newI]); np.savez(W+'scene.npz',T=T,C=C,I=I); pickle.dump(N+add,open(W+'scene.pkl','wb')); print(len(T),'triangles',len(add),'parts replaced')
