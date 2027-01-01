"""Moving previews for the gallery: clip.py OUTDIR page:seconds[:distance[:js]] ...   (needs playwright, pillow, imageio-ffmpeg)
Starts the page's job, runs it ahead by so many seconds, then films 3.2 s (sped up 2.4 times) with the camera close to the robot. -> OUTDIR/page.mp4 and a strip page.png to look at."""
import sys,io,base64,time,subprocess,pathlib
import imageio_ffmpeg
from playwright.sync_api import sync_playwright
from PIL import Image
OUT=pathlib.Path(sys.argv[1]);OUT.mkdir(parents=True,exist_ok=True);N,FPS,STEP,W,H=48,15,.16,384,288
READY="""([t,dist])=>{const f=P3.app.frame,v=P3.view;P3.scene.showLabels=false;let at=null
 P3.app.frame=dt=>{if(f)f(dt);const goal=[sim.pose[0],sim.pose[1],P3.bot.z+45];at=at?at.map((a,i)=>a+(goal[i]-a)*.16):goal;v.at=at.slice();v.dist=dist}
 const end=performance.now()+60000;for(let k=0;k<t*4&&performance.now()<end;k++){P3.skip(.25);for(let j=0;j<3;j++)P3.app.frame(.05)}at=null
 window.__c=document.createElement('canvas');__c.width=%d;__c.height=%d}"""%(W,H)
SNAP="""(step)=>{P3.skip(step);const f=window.__f;window.__f=null;f&&f(performance.now());const g=__c.getContext('2d');for(const x of document.querySelectorAll('#stage canvas'))g.drawImage(x,0,0,__c.width,__c.height);return __c.toDataURL('image/jpeg',.93)}"""
# rev-f-walk has its own engine, which goes by the clock of the pictures: it gets a clock of its own
OWNREADY="""([t,zoom])=>{for(const b of document.querySelectorAll('#chores button'))if(b.textContent==='Tidy everything')b.click();cam.zoom=zoom;window.__t=1000
 window.__go=s=>{for(let e=__t+s*1000;__t<e;){__t+=40;const f=window.__f;window.__f=null;f&&f(__t)}};__go(t);window.__c=document.createElement('canvas');__c.width=%d;__c.height=%d}"""%(W,H)
OWNSNAP=SNAP.replace("P3.skip(step);const f=window.__f;window.__f=null;f&&f(performance.now());","__go(step);")
with sync_playwright() as p:
    b=p.chromium.launch(executable_path="/home/pstecklein/.cache/ms-playwright/chromium_headless_shell-1255/chrome-headless-shell-linux64/chrome-headless-shell",args=["--use-gl=angle","--use-angle=vulkan","--enable-features=Vulkan","--ignore-gpu-blocklist"])
    for job in sys.argv[2:]:
        page,t,dist,js=(job.split(':',3)+['','',''])[:4];t0=time.time()
        try:
            g=b.new_page(viewport={"width":820,"height":640});g.set_default_timeout(100000);g.add_init_script("window.__f=null;window.requestAnimationFrame=f=>{window.__f=f;return 1}")
            g.goto(f"http://127.0.0.1:8137/{page}.html");g.add_style_tag(content="#stage{position:fixed!important;left:0;top:0;width:768px!important;height:576px!important;margin:0!important;border-radius:0!important;z-index:99}")
            own=page=="rev-f-walk"
            own or g.evaluate("()=>{"+(js or "document.querySelector('#go,button.go').click()")+"}");g.evaluate(OWNREADY if own else READY,[float(t or 25),float(dist or (1 if own else 1150))])
            snap=OWNSNAP if own else SNAP;g.evaluate(snap,0);fr=[base64.b64decode(g.evaluate(snap,STEP).split(',')[1]) for _ in range(N)];g.close()
            q=subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(),'-y','-loglevel','error','-f','image2pipe','-framerate',str(FPS),'-c:v','mjpeg','-i','-','-an','-c:v','libx264','-preset','veryslow','-crf','27','-pix_fmt','yuv420p','-movflags','+faststart',str(OUT/f'{page}.mp4')],input=b''.join(fr),capture_output=True)
            s=Image.new('RGB',(W*4,H))
            for i,k in enumerate((0,15,31,47)): s.paste(Image.open(io.BytesIO(fr[k])),(W*i,0))
            s.save(OUT/f'{page}.png');print(page,(OUT/f'{page}.mp4').stat().st_size//1024,'KB',round(time.time()-t0,1),'s',q.stderr.decode()[:200],flush=True)
        except Exception as e: print(page,'FAIL',str(e)[:300],flush=True)
    b.close()
