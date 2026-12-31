"""model through the photo cameras.  view.py scene            -> gathers the scene (mesh cache)
   view.py out.jpg photo x0 y0 x1 y1 width [stack|side|model]  -> photo crop and model from the same camera"""
import sys, os, numpy as np, pickle; W='/tmp/claude-1000/s/059416708637/scratchpad/bay/'; sys.path.insert(0,W); sys.path.insert(0,'/home/Derniera/Mazda/Model/cad')
BAY=('m_bottom','m_head','m_timing','m_intake','m_manifold','m_gearbox','m_front','m_steer','m_exhaust','m_cooling','m_body','m_misc','m_wire','m_shell2','m_shell')
def scene(raw=True):
    os.chdir('/home/Derniera/Mazda/Model/cad'); import asm, preview, fasteners; D=asm.load(list(BAY),raw=raw); T=[];C=[];I=[];N=[]
    for m,q in D.items():
        for p in q['parts']:
            if p.get('mot') in ('hood','boot','doorF','doorR','stay') or p['id'].startswith(('shl.hood.','shl.door','shl.glass','shl.ws','shl.roof','shl.side')) or p['id'] in ('shl.hood',): continue
            n=len(N); N.append(p['id']); F=p['at']; det=np.linalg.det(F[:3,:3])
            for v,t,mat,*_ in q['geo'][p['geo']]:
                w=v@F[:3,:3].T+F[:3,3]; t=np.asarray(t); t=t if det>0 else t[:,::-1]
                if w[:,0].min()<-900: continue
                T.append(w[t]); C.append(np.tile(col(mat,p['id']),(len(t),1))); I.append(np.full(len(t),n))
        for b in q['bolts']:
            if b['at'][0,3]<-600: continue
            n=len(N); N.append('bolt:'+b['n'])
            for s,mat in fasteners.get(b['spec'])[0]:
                me=s.m.to_mesh(); v=np.asarray(me.vert_properties)[:,:3].astype(float); F=b['at']; w=v@F[:3,:3].T+F[:3,3]; t=np.asarray(me.tri_verts); T.append(w[t]); C.append(np.tile((.62,.58,.42),(len(t),1))); I.append(np.full(len(t),n))
    T=np.vstack(T).astype(np.float32); np.savez(W+'scene.npz',T=T,C=np.vstack(C).astype(np.float32),I=np.concatenate(I)); pickle.dump(N,open(W+'scene.pkl','wb')); print(len(T),'triangles',len(N),'parts')
MC=dict(paint_body=(.80,.77,.70),paint_under=(.2,.2,.2),plastic_white=(.88,.86,.76),plastic_black=(.13,.13,.14),plastic_blue=(.2,.4,.8),plastic_yellow=(.9,.75,.1),alu=(.72,.72,.73),steel_zinc=(.72,.70,.62),steel_painted=(.2,.2,.2),steel_dark=(.3,.3,.31),steel=(.66,.66,.67),iron=(.35,.30,.27),rubber=(.15,.15,.16),glass=(.6,.7,.7),brass=(.75,.6,.3),copper=(.7,.4,.3),lead=(.5,.5,.52),paint_black=(.12,.12,.12))
def col(m,i=''):
    for w,c in (('cable_blue',(.12,.25,.75)),('plastic_cream',(.86,.82,.62)),('plastic_amber',(.72,.52,.18)),('paint_olive',(.40,.39,.28)),('paint_silver',(.72,.73,.74)),('zinc',(.66,.57,.36)),('plastic_clear',(.86,.84,.72)),('plastic_natural',(.74,.73,.69)),('plastic_fog',(.5,.52,.53)),('plastic_maroon',(.42,.12,.14)),('rubber_red',(.75,.12,.1)),('rubber_brown',(.3,.2,.15)),('plastic_natural',(.86,.84,.72))):
        if m==w: return c
    for k,v in MC.items():
        if m.startswith(k): return v
    for w,c in (('blue',(.15,.3,.8)),('red',(.75,.12,.1)),('yellow',(.9,.75,.1)),('green',(.1,.5,.25)),('orange',(.85,.4,.1)),('white',(.85,.85,.82)),('grey',(.45,.45,.45)),('foam',(.2,.2,.2))):
        if w in m: return c
    return (.4,.4,.42)
def render(ph,x0,y0,x1,y1,w,back=(.92,.94,.96)):
    from embreex import rtcore_scene as rs; from embreex.mesh_construction import TriangleMesh; from fr import C as CAM, Sm; import geo
    Z=np.load(W+'scene.npz'); T,C,I=Z['T'],Z['C'],Z['I'];
    hd=[x for x in os.environ.get('HIDE','').split(',') if x]
    if hd:
        N=pickle.load(open(W+'scene.pkl','rb')); bad=np.array([any(n.startswith(h) for h in hd) for n in N]); k_=~bad[I]; T,C,I=T[k_],C[k_],I[k_]
    sc=rs.EmbreeScene(); TriangleMesh(sc,T); k=w/(x1-x0); h=int(round((y1-y0)*k)); u,v=np.meshgrid(x0+(np.arange(w)+.5)/k,y0+(np.arange(h)+.5)/k); c=CAM[ph]; X,Y=geo.und(c,u.ravel(),v.ravel()); d=np.stack([X,Y,np.ones_like(X)],1)@c['R']; o=-c['R'].T@c['t']; o=Sm[1]@o+Sm[2]; d=d@Sm[1].T; d/=np.linalg.norm(d,axis=1)[:,None]
    q=sc.run(np.broadcast_to(o,d.shape).astype(np.float32).copy(),d.astype(np.float32),output=1); f=q['primID']; hit=f>=0; nr=np.cross(T[:,1]-T[:,0],T[:,2]-T[:,0]); nr/=np.linalg.norm(nr,axis=1)[:,None]+1e-12
    im=np.tile(np.array(back),(len(d),1)); n=nr[f[hit]]; n*=-np.sign((n*d[hit]).sum(1))[:,None]; P=o+d[hit]*q['tfar'][hit][:,None]; head=np.abs((n*d[hit]).sum(1)); up=np.clip(n[:,2],0,1)
    # ambient occlusion from a few directions
    rng=np.random.default_rng(0); A=np.zeros(len(P)); K=10
    for _ in range(K):
        e=rng.normal(size=3); e/=np.linalg.norm(e); e=e if e[2]>0 else -e; e=e*[1,1,1.3]; s=np.where(((n@e)>0)[:,None],e,e-2*(n@e)[:,None]*n); g=sc.run((P+n*.4).astype(np.float32),s.astype(np.float32),output=1); A+=np.where(g['primID']>=0,np.clip(g['tfar']/220,0,1),1.)
    A/=K; im[hit]=np.clip(C[f[hit]]*(.18+.62*head+.25*up)[:,None]*(.25+.75*A)[:,None]*1.25,0,1)
    ID=np.where(hit,I[np.where(hit,f,0)],-1).reshape(h,w); im=im.reshape(h,w,3); ed=np.zeros((h,w),bool); ed[:,1:]|=ID[:,1:]!=ID[:,:-1]; ed[1:]|=ID[1:]!=ID[:-1]; im[ed]*=.45
    return (im**(1/1.15)*255).astype(np.uint8), ID
if __name__=='__main__':
    if sys.argv[1]=='scene': scene(len(sys.argv)<3); sys.exit()
    from PIL import Image; out,ph,x0,y0,x1,y1,w=sys.argv[1],f'p{int(sys.argv[2]):02d}',*map(int,sys.argv[3:8]); mode=sys.argv[8] if len(sys.argv)>8 else 'side'; im,ID=render(ph,x0,y0,x1,y1,w); np.save(W+'ids.npy',ID); M=Image.fromarray(im)
    if mode=='model': M.save(out,quality=90)
    else:
        F=Image.open(W+f'ph/{ph}.jpg').convert('RGB').crop((x0,y0,x1,y1)).resize(M.size,Image.LANCZOS); S=Image.new('RGB',(2*M.width+6,M.height) if mode=='side' else (M.width,2*M.height+6),'white'); S.paste(F,(0,0)); S.paste(M,(M.width+6,0) if mode=='side' else (0,M.height+6)); S.save(out,quality=90)
