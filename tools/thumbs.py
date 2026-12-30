"""renders the small pictures of the views for the phone interface -> viewer/src/thumbs.js      .venv/bin/python tools/thumbs.py /path/to/chrome
Needed only when the look of the model has changed. Works with Chrome or Chromium (also chrome-headless-shell) and the Python package websockets. Afterwards run ./rebuild.sh"""
import asyncio, base64, io, json, os, subprocess, sys, tempfile, time, urllib.request
import websockets
from PIL import Image
V = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'viewer'); URL = 'file://' + os.path.abspath(os.path.join(V, 'phone', 'index.html')) + '#phone'; PORT = 9455; W, H = 480, 310


async def shoot(ws):
    n = 0
    async def cmd(m, **p):
        nonlocal n; n += 1; i = n; await ws.send(json.dumps(dict(id=i, method=m, params=p)))
        while True:
            r = json.loads(await asyncio.wait_for(ws.recv(), 60))
            if r.get('id') == i:
                if 'error' in r: raise RuntimeError(r['error'])
                return r['result']
    async def js(c): return (await cmd('Runtime.evaluate', expression=c, awaitPromise=True, returnByValue=True))['result'].get('value')
    await cmd('Emulation.setDeviceMetricsOverride', width=W, height=H, deviceScaleFactor=2, mobile=True); await cmd('Page.navigate', url=URL)
    for _ in range(150):
        await asyncio.sleep(.2)
        if await js('!!window.MZAPP'): break
    else: raise SystemExit('The viewer did not start. Run ./rebuild.sh first.')
    await js("document.head.append(Object.assign(document.createElement('style'), { textContent: '.pnav,.fabs,.pchips,.phow,.psheet,.toast{display:none!important}.stage,body,html{background:transparent!important}' })); MZAPP.ui.size(%d, %d); MZAPP.applyCam(); MZAPP.lightMode('studio'); MZAPP.still.lamps(96); 1" % (W, H))
    await cmd('Emulation.setDefaultBackgroundColorOverride', color=dict(r=0, g=0, b=0, a=0)); out = {}
    for v in await js('MZAPP.PRE.map(p => p[0])'):
        await js(f"(async () => {{ MZAPP.ui.go({json.dumps(v)}); await new Promise(r => setTimeout(r, 1400)); const t = performance.now(); while (MZAPP.still.n < MZAPP.still.max && performance.now() - t < 20000) await new Promise(r => setTimeout(r, 60)); }})()")
        im = Image.open(io.BytesIO(base64.b64decode((await cmd('Page.captureScreenshot', format='png'))['data']))).convert('RGBA').resize((240, 155), Image.LANCZOS); b = io.BytesIO(); im.save(b, 'webp', quality=72, method=6); out[v] = 'data:image/webp;base64,' + base64.b64encode(b.getvalue()).decode()
    open(os.path.join(V, 'src', 'thumbs.js'), 'w').write('// small pictures of the views for the phone interface, made by tools/thumbs.py\nexport const THUMB = ' + json.dumps(out, indent=1) + ';\n'); print(len(out), 'pictures')


async def main(chrome):
    with tempfile.TemporaryDirectory() as d:
        p = subprocess.Popen([chrome, '--headless', f'--remote-debugging-port={PORT}', '--user-data-dir=' + d, '--no-first-run', '--allow-file-access-from-files', '--hide-scrollbars', '--ignore-gpu-blocklist', '--use-angle=gl-egl', 'about:blank'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        try:
            for _ in range(50):
                time.sleep(.2)
                try: L = json.loads(urllib.request.urlopen(f'http://127.0.0.1:{PORT}/json/list').read()); break
                except OSError: pass
            async with websockets.connect(next(x for x in L if x['type'] == 'page')['webSocketDebuggerUrl'], max_size=None) as ws: await shoot(ws)
        finally: p.terminate(); p.wait()


if __name__ == '__main__': asyncio.run(main(sys.argv[1]))
