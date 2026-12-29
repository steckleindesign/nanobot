"""look.py out.png page[:js] ...  : one picture per page (2 per row, 800x600 each), drawn exactly once, fast. Nothing runs while the picture is taken.
js: run after the page is built, before the picture, e.g. "slippers:P3.skip(40);P3.app.frame(.05)"  or "nap:Object.assign(P3.view,{az:-60,el:12,dist:2500})" or "lift:@/abs/path/file.js"
Prints for every page: ms, objects, triangles, page errors. At most 6 pages in one call; one is drawn at a time and calls wait in line."""
import sys,io,base64,pathlib
from concurrent.futures import ThreadPoolExecutor
import os; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import share; share.place(quick=True)
from playwright.sync_api import sync_playwright
from PIL import Image
SNAP="""()=>{const t=performance.now();for(let k=0;k<2;k++){const f=window.__f;window.__f=null;f&&f(performance.now())}
 const c=document.createElement('canvas'),s=[...document.querySelectorAll('#stage canvas')];c.width=s[0].width;c.height=s[0].height;const g=c.getContext('2d');for(const x of s)g.drawImage(x,0,0,c.width,c.height);let n=0;for(const o of P3.scene.objects)if(o.visible)n+=o.mesh.count/3;return [c.toDataURL('image/png'),performance.now()-t,P3.scene.objects.length,n]}"""
def shot(a):
    page,_,js=a.partition(':')
    try:
        with sync_playwright() as p:
            b=p.chromium.launch(executable_path="/home/pstecklein/.cache/ms-playwright/chromium_headless_shell-1255/chrome-headless-shell-linux64/chrome-headless-shell",args=["--use-gl=angle","--use-angle=vulkan","--enable-features=Vulkan","--ignore-gpu-blocklist"])
            pg=b.new_page(viewport={"width":820,"height":640}); pg.set_default_timeout(90000); seen=set()
            pg.on("pageerror",lambda e:print("ERROR",page,str(e)[:900],flush=True)); pg.on("console",lambda m:m.type in("error","warning") and "ReadPixels" not in m.text and m.text[-60:] not in seen and (seen.add(m.text[-60:]),print("LOG",page,m.text[:300],flush=True)))
            pg.add_init_script("window.__f=null;window.requestAnimationFrame=f=>{window.__f=f;return 1}")
            pg.goto(f"http://127.0.0.1:8137/{page}.html"); pg.add_style_tag(content="#stage{position:fixed!important;left:0;top:0;width:800px!important;height:600px!important;margin:0!important;border-radius:0!important;z-index:99}")
            if js.startswith('@'): js=pathlib.Path(js[1:]).read_text()
            if js: pg.evaluate("()=>{"+js+"}")
            d,ms,n,t=pg.evaluate(SNAP); b.close(); print(page,round(ms),'ms',n,'objects',round(t/1000),'k triangles',flush=True)
            return Image.open(io.BytesIO(base64.b64decode(d.split(',')[1]))).convert('RGB').resize((800,600))
    except Exception as e: print('FAIL',page,str(e)[:400]); return Image.new('RGB',(800,600),'red')
jobs=sys.argv[2:8]
with ThreadPoolExecutor(1) as ex: ims=list(ex.map(shot,jobs))
c=Image.new("RGB",(800*min(2,len(ims)),600*((len(ims)+1)//2)))
for k,i in enumerate(ims): c.paste(i,(800*(k%2),600*(k//2)))
c.save(sys.argv[1])
