"""runs viewer/src/kin.js in my headless Chrome (port 9444) for a list of positions -> scratch poses.json"""
import sys, json, asyncio, subprocess, urllib.request, websockets; sys.path.insert(0,'/home/Derniera/Mazda/Model/cad')
SP='/tmp/claude-1000/s/059416708637/scratchpad'; M='/home/Derniera/Mazda/Model'
subprocess.run([M+'/tools/esbuild',SP+'/kt.js','--bundle','--minify-whitespace','--format=iife',f'--alias:three={M}/viewer/src/lib/three.module.js','--outfile='+SP+'/kt.min.js','--log-level=warning'],check=True,cwd=M)
import asm, kinconst
K=kinconst.const(asm.load(asm.MODS,raw=True)); S=dict(rest={})
for a in range(0,720,30): S[f'crank{a}']=dict(phi=a,gin=a)
for g in (-1,1,2,3,4,5): S[f'gear{g}']=dict(gear=g,gin=17,gout=5,clutch=1)
S['throttle']=dict(throttle=1); S['vics']=dict(vics=1); S['vics.5']=dict(vics=.5); S['clutch']=dict(clutch=1)
for st in (-1,0,1):
    for q in (-70,0,70):
        if st or q: S[f'steer{st:+d}_bump{q:+d}']=dict(steer=st,qf=q,qr=q)
S['steer+.5']=dict(steer=.5); S['steer-.5']=dict(steer=-.5); S['roll+']=dict(rollf=45,rollr=45); S['roll-']=dict(rollf=-45,rollr=-45)
for k in ('hood','boot','doorF','doorR','fuel'):
    for v in (.06,.2,.5,1): S[f'open_{k}{v}']={k:v}
async def main():
    L=json.loads(urllib.request.urlopen('http://127.0.0.1:9444/json/list').read()); pg=[x for x in L if x['type']=='page'][0]
    async with websockets.connect(pg['webSocketDebuggerUrl'],max_size=None) as ws:
        n=0
        async def cmd(m,**p):
            nonlocal n; n+=1; i=n; await ws.send(json.dumps(dict(id=i,method=m,params=p)))
            while True:
                r=json.loads(await asyncio.wait_for(ws.recv(),60))
                if r.get('id')==i: return r['result']
        await cmd('Page.navigate',url='about:blank'); await asyncio.sleep(.3)
        js=open(SP+'/kt.min.js').read()+f';(()=>{{const K={json.dumps(K)},S={json.dumps(S)},o={{}};for(const n in S){{const k=new KIN(K);k.springs=K.spr?{{F:{{z0:K.spr.F[0],H:K.spr.F[1]}},R:{{z0:K.spr.R[0],H:K.spr.R[1]}}}}:{{}};Object.assign(k.s,S[n]);const G=k.update();o[n]={{}};for(const m in G)o[n][m]=G[m].elements.map(v=>+v.toFixed(7));}}return JSON.stringify(o)}})()'
        r=await cmd('Runtime.evaluate',expression=js,returnByValue=True)
        if 'exceptionDetails' in r: print('EXC',str(r['exceptionDetails'])[:600]); return
        o=json.loads(r['result']['value']); json.dump(o,open(SP+'/bay/poses.json','w'),separators=(',',':')); print(len(o),'positions',len(o['rest']),'motions'); R=o['rest']; print('largest movement at rest',max(abs(R[m][i]-(1 if i%5==0 else 0)) for m in R for i in range(16)))
        old=json.load(open(M+'/reference/poses.json')); print('old',len(old),len(old['rest'])); 
        for p in ('throttle','vics','steer+1_bump+0','steer+0_bump+70'): print(p,{m:round(max(abs(o[p][m][i]-old[p][m][i]) for i in range(16)),3) for m in o[p] if m in old[p] and max(abs(o[p][m][i]-old[p][m][i]) for i in range(16))>.01})
asyncio.run(main())
