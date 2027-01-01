# usage: walk_strip.py [FINISH [NAME]]   FINISH: 0 clay, 1 sage, 2 graphite; writes NAME.webp and NAME_view.png to S
import base64,io,json,sys
from playwright.sync_api import sync_playwright
from PIL import Image
S='/tmp/claude-1000/s/694081640471/scratchpad/web/'
N=24;FIN=int(sys.argv[1]) if len(sys.argv)>1 else 0;NAME=sys.argv[2] if len(sys.argv)>2 else 'walk'
with sync_playwright() as p:
    b=p.chromium.launch(executable_path="/home/pstecklein/.cache/ms-playwright/chromium_headless_shell-1255/chrome-headless-shell-linux64/chrome-headless-shell",args=["--use-gl=angle","--use-angle=vulkan","--enable-features=Vulkan","--ignore-gpu-blocklist"])
    g=b.new_page(viewport={'width':1200,'height':900},device_scale_factor=2);g.on('pageerror',lambda e:print('ERR',e))
    g.add_init_script("window.requestAnimationFrame=f=>1")
    g.route('**/rev-f-stage.js',lambda r:r.fulfill(body='',content_type='text/javascript'))
    g.goto('http://127.0.0.1:8137/rev-f-walk.html');g.wait_for_timeout(1500)
    r=g.evaluate("""([N,FIN])=>{
      finish=FIN
      GAITS.Crawl.duty=.78;GAITS.Crawl.lean=8
      Object.assign(set,{gait:'Crawl',speed:53,dir:0,turn:0,rate:.8,step:18,height:34});changed();reset();sim.order=null
      const T=1/set.rate,dt=T/N/20;let v=[]
      for(let i=0;i<20*N*2;i++)advance(dt)           // steady (2 cycles), well inside the mat
      sim.phase=Math.round(sim.phase*N)/N%1
      const st=document.getElementById('stage');st.style.cssText+=';width:1040px;height:560px;max-width:none;aspect-ratio:auto;min-height:0';
      cam.az=-72;cam.el=3.2;cam.follow=false;cam.zoom=1;showFeet=false
      for(const a of assets)a.colors=a.colors.map(c=>c[0]<.35?c.map(x=>x*1.0+.13):c)   // the black servos a little lighter, to show on the dark page
      drawThings=()=>{}
      const P0=sim.phase,A0=sim.air.slice(),out=[],x0=sim.pose[0];let bad=0
      for(let n=0;n<N;n++){const b=bodyPose();cam.at=[sim.pose[0],sim.pose[1]];draw();out.push(document.getElementById('robot').toDataURL());bad+=sim.bad.filter(Boolean).length;for(let k=0;k<20;k++)advance(dt)}
      const floor=project([sim.pose[0],sim.pose[1],0]);const cs=document.getElementById('robot')
      return {phase0:P0,air0:A0,out,stride:sim.pose[0]-x0,limit:limit.k,why:limit.why,bad,scale,rx:right[0],W,H,cw:cs.width,floor,mid:H/2+MID*up[2]*scale}}""",[N,FIN])
    b.close()
fr=[Image.open(io.BytesIO(base64.b64decode(x.split(',')[1]))).convert('RGBA') for x in r.pop('out')]
print(r)
bb=[f.getbbox() for f in fr];box=(min(x[0] for x in bb),min(x[1] for x in bb),max(x[2] for x in bb),max(x[3] for x in bb));print('box',box)
w,h=box[2]-box[0],box[3]-box[1];FW=256;FH=round(FW*h/w)
sh=Image.new('RGBA',(FW*6,FH*4))
for i,f in enumerate(fr): sh.paste(f.crop(box).resize((FW,FH),Image.LANCZOS),((i%6)*FW,(i//6)*FH))
sh.save(S+NAME+'.webp',quality=82,method=6,alpha_quality=90)
px=r['cw']/r['W'];print('frame',FW,FH,'stride as share of frame width',r['stride']*r['scale']*r['rx']*px/w)
import os;print(os.path.getsize(S+NAME+'.webp')//1024,'KB')
bg=Image.new('RGB',sh.size,(11,15,14));bg.paste(sh,(0,0),sh);bg.save(S+NAME+'_view.png')
