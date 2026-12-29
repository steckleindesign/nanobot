"""series.py <url> <out.png> <t1,t2,...>: pictures of the running job with the follow camera settled (4 per row)"""
import sys,io,re
import os,sys; sys.path.insert(0,os.path.dirname(os.path.abspath(__file__))); import share; share.place()
from playwright.sync_api import sync_playwright
from PIL import Image
url,out,ts=sys.argv[1],sys.argv[2],[int(x) for x in sys.argv[3].split(',')]
gate="(()=>{const r=window.requestAnimationFrame.bind(window);window.__draw=false;window.requestAnimationFrame=f=>r(t=>{const go=()=>window.__draw?f(performance.now()):setTimeout(go,150);go()})})()"
with sync_playwright() as p:
    b=p.chromium.launch(executable_path="/home/pstecklein/.cache/ms-playwright/chromium_headless_shell-1255/chrome-headless-shell-linux64/chrome-headless-shell",args=["--use-gl=angle","--use-angle=vulkan","--enable-features=Vulkan","--ignore-gpu-blocklist"])
    pg=b.new_page(viewport={"width":800,"height":600}); pg.set_default_timeout(300000); pg.add_init_script(gate); pg.goto(url); pg.wait_for_timeout(500)
    pg.add_style_tag(content="#stage{position:fixed!important;left:0;top:0;width:640px!important;height:480px!important;margin:0!important;border-radius:0!important;z-index:99}")
    pg.evaluate("document.querySelector('button.go').click();P3.app.paused=true"); t=0; ims=[]
    for x in ts:
        pg.evaluate(f"(()=>{{for(let k={t*4};k<{x*4};k++){{P3.skip(.25);for(let j=0;j<5;j++)P3.app.frame(.05)}}}})()"); t=x
        pg.evaluate("window.__draw=true"); pg.wait_for_timeout(900); pg.evaluate("window.__draw=false"); pg.wait_for_timeout(250)
        ims.append(Image.open(io.BytesIO(pg.screenshot(clip={"x":0,"y":0,"width":640,"height":480})))); print(x,pg.evaluate("document.querySelector('#task').textContent"),flush=True)
    b.close()
w=min(3,len(ims)); c=Image.new("RGB",(640*w,480*((len(ims)+w-1)//w)))
for k,i in enumerate(ims): c.paste(i,(640*(k%w),480*(k//w)))
c.save(out)
