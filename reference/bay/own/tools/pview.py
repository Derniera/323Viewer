"""pview.py: the real viewer seen through the camera of a photo.  pview.py out.jpg photo width [hide,ids,...]   (my Chrome on port 9444, page already loaded with the engine bay)"""
import sys, json, asyncio, base64, urllib.request, websockets, numpy as np
sys.path.insert(0,'/tmp/claude-1000/s/059416708637/scratchpad/bay'); import circ
from circ import *
from geo import C
def matrices(ph,W=2212.,H=1659.,N=60.,F=20000.):
    c=C[ph]; s,R,t=Sm; V=c['R']@R.T; T=s*c['t']-V@t; M=np.eye(4); M[:3,:3]=V; M[:3,3]=T; M=np.diag([1,-1,-1,1.])@M; f=c['f']; P=np.array([[2*f/W,0,1-2*c['cx']/W,0],[0,2*f/H,2*c['cy']/H-1,0],[0,0,-(F+N)/(F-N),-2*F*N/(F-N)],[0,0,-1,0]]); return M,P
async def main():
    out,k,w=sys.argv[1],int(sys.argv[2]),int(sys.argv[3]); M,P=matrices(f'p{k:02d}'); hide=sys.argv[4].split(',') if len(sys.argv)>4 else []
    L=json.loads(urllib.request.urlopen('http://127.0.0.1:9444/json/list').read()); pg=[x for x in L if x['type']=='page'][0]
    async with websockets.connect(pg['webSocketDebuggerUrl'],max_size=None) as ws:
        js="""(async()=>{const A=window.MZAPP,V=%s,P=%s,w=%d,h=Math.round(w*.75),hide=%s; let sc=A.parts[0].mesh||A.parts[0].obj||A.parts[0].o; let o=A.cam.parent; const any=[...A.parts].map(p=>p.mesh||p.o||p.obj||p.g).find(x=>x&&x.isObject3D); let s=any; while(s.parent)s=s.parent; const c=A.cam.clone(); c.matrixAutoUpdate=false; c.matrixWorldInverse.set(...V.flat()); c.matrixWorld.copy(c.matrixWorldInverse).invert(); c.matrix.copy(c.matrixWorld); c.matrixWorldAutoUpdate=false; c.projectionMatrix.set(...P.flat()); c.projectionMatrixInverse.copy(c.projectionMatrix).invert(); const R=A.R, z=R.getSize(new c.position.constructor()), pr=R.getPixelRatio(); R.setPixelRatio(1); R.setSize(w,h,false); R.render(s,c); const u=R.domElement.toDataURL('image/jpeg',.92); R.setPixelRatio(pr); R.setSize(z.x,z.y,false); A.redraw&&A.redraw(); return u;})()"""%(json.dumps(M.tolist()),json.dumps(P.tolist()),w,json.dumps(hide))
        await ws.send(json.dumps(dict(id=1,method='Runtime.evaluate',params=dict(expression=js,awaitPromise=True,returnByValue=True))))
        while True:
            r=json.loads(await asyncio.wait_for(ws.recv(),100))
            if r.get('id')==1: break
        v=r['result'].get('result',{}).get('value'); 
        if not v or not str(v).startswith('data:'): print('no picture',str(r)[:800]); return
        open(out,'wb').write(base64.b64decode(v.split(',',1)[1])); print(out,'ok')
asyncio.run(main())
