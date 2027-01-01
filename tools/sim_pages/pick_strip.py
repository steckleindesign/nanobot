# Nanobot picks a toy brick off the line it walks on and drops it in its tray: pictures for the front page, matching walk_strip.py (same camera, scale and gait).
# usage: pick_strip.py try            tries the four moments of the cycle with all feet down
#        pick_strip.py make QUARTER N writes pick.webp (robot) and pick-bricks-COLOUR.webp (the brick alone, already cut where the robot hides it) to S
import base64,io,json,sys
from concurrent.futures import ThreadPoolExecutor
from playwright.sync_api import sync_playwright
from PIL import Image
S='/tmp/claude-1000/s/694081640471/scratchpad/web/'
WALK=(396,488,1756,932)                                   # the crop box of walk_strip.py; the stage is 160 pixels taller here, half of it above, twice the pixels
JS="""([Q,N,shots])=>{
  const DT=1/360
  GAITS.Crawl.duty=.78;GAITS.Crawl.lean=8
  Object.assign(set,{gait:'Crawl',speed:53,dir:0,turn:0,rate:.8,step:18,height:34,stance:0});changed();physics.clear();things.length=0;auto.job=null;auto.queue=[];auto.all=false;auto.steps=null;reset();sim.order=null
  const T=1/set.rate,dt=T/24/20;for(let i=0;i<960;i++)advance(dt)
  sim.phase=Math.round(sim.phase*24)/24%1;const start=sim.pose.slice()
  for(let i=0;i<Q*120+4;i++)advance(dt)
  const st=document.getElementById('stage');st.style.cssText+=';width:1040px;height:720px;max-width:none;aspect-ratio:auto;min-height:0'
  cam.az=-72;cam.el=3.2;cam.follow=false;cam.zoom=1;showFeet=false
  if(!window.lit){window.lit=1;for(const a of assets)a.colors=a.colors.map(c=>c[0]<.35?c.map(x=>x+.13):c)}
  const air=sim.air.slice(),L0=sim.lean.slice();sim.v=[0,0,0];sim.order=[0,0,0];sim.leanAim=L0.slice();sim.air=[false,false,false,false];sim.feet.forEach(f=>f[2]=0)
  cam.at=[sim.pose[0],sim.pose[1]];camera()
  // where the brick has to lie for the near front leg
  const i=1,psi=SY[i]*AIM,r=radius(),L=leanFor(i,sim.feet.map(f=>toBody(sim.pose,f))),c=toWorld(sim.pose,[C.HX+r*Math.cos(psi*D)+L[0],SY[i]*C.HY+r*Math.sin(psi*D)+L[1]])
  const brick=addBrick(c[0],c[1],4.9,psi-90,0);placeSolids();for(const k of solid)k.box.mp=k.box.m
  let failed=false;const tick=()=>{if(auto.steps&&auto.steps[0]&&auto.steps[0].lean===null)auto.steps[0].lean=L0;if(auto.job&&!auto.steps){auto.job=null;failed=true}if(auto.job)runSteps(DT);advance(DT);world(DT)}
  for(let k=0;k<60;k++){advance(DT);world(DT)}
  const phase=sim.phase,job={thing:brick,leg:i,sign:0,phase:'arm',t:0,tick:0,tries:0};auto.job=job
  // the run: remember the state often, choose N pictures afterwards
  const log=[],said=[];let worst=1e9,bad=0,why=null;const aim0=aim;begin(job);auto.steps[1].run=()=>{const l=lie(brick),b=bodyPose(),G=[GRIP,0,3.6+Math.min(l.w,28)/2+2.5],p=[...toBody(b,l.c),Math.max(l.c[2],5.6)-sim.h],up=place(i,[...toBody(b,sim.feet[i]),20-sim.h]),pre=[24,20,16,13].map(d=>reach(i,[p[0],p[1],p[2]+d],G,l.open)).find(q=>q),down=reach(i,p,G,l.open),off=Math.atan2(p[1]-SY[i]*C.HY,p[0]-C.HX)/D+b[2]-Math.atan2(l.a[1],l.a[0])/D;why={up:up&&allowed(i,up),lifted:up&&clear(i,job.from,up),pre:!!pre,down:!!down,drop:pre&&down&&clear(i,pre,down),way:up&&pre&&!!path(i,up,pre),askew:Math.abs(off-180*Math.round(off/180)),w:l.w,z:l.c[2]};aim0(job)}
  for(let k=0;k<360*25&&auto.job;k++){tick();if(auto.said!==said[said.length-1])said.push(auto.said);const b=balance();if(b.margin!=null)worst=Math.min(worst,b.margin);bad+=sim.bad.filter(Boolean).length
   if(k%6===0)log.push({q:sim.q.map(q=>q.slice()),lean:sim.lean.slice(),h:sim.h,x:brick.bodies[0].x.slice(),r:[...brick.bodies[0].q],held:!!brick.bodies[0].held,at:brick.at})}
  const res={failed,why,Q,phase,air,said,secs:log.length*6/360,worst,bad,at:brick.at,moved:Math.hypot(sim.pose[0]-cam.at[0],sim.pose[1]-cam.at[1]),grip:log.findIndex(l=>l.held)/log.length,brick:project([c[0],c[1],4.8])}
  if(!shots)return res
  // time between pictures: even in how far things move, so waits take no pictures
  const w=[0];for(let k=1;k<log.length;k++){const a=log[k],b=log[k-1];let d=0;a.q.forEach((q,m)=>q.forEach((v,j)=>d+=Math.abs(v-b.q[m][j])));d+=1.2*Math.hypot(...a.x.map((v,j)=>v-b.x[j]))+2*Math.hypot(a.lean[0]-b.lean[0],a.lean[1]-b.lean[1]);w.push(w[k-1]+Math.min(d,14)+.35)}
  const pick=[];for(let n=0;n<N;n++){const t=w[w.length-1]*n/(N-1);pick.push(w.findIndex(v=>v>=t-1e-9))}
  const real=gl.drawElements.bind(gl);let mode='robot',colour=[1,1,1]
  gl.drawElements=(...a)=>{gl.colorMask(mode==='robot',mode==='robot',mode==='robot',mode==='robot');real(...a);gl.colorMask(true,true,true,true)}
  drawThings=(model,color,glow)=>{if(mode==='robot')return;gl.uniform1f(glow,0);gl.uniformMatrix4fv(model,false,physics.toMatrix(brick.bodies[0].x,brick.bodies[0].q));gl.uniform3fv(color,colour);gl.bindVertexArray(brickMesh.vao);real(gl.TRIANGLES,brickMesh.count,gl.UNSIGNED_SHORT,0)}
  if(!brickMesh)buildMeshes()
  const cv=document.getElementById('robot'),out={robot:[]},put=l=>{sim.q=l.q;sim.lean=l.lean;sim.h=l.h;sim.leanAim=l.lean;brick.bodies[0].x=l.x;brick.bodies[0].q=l.r}
  const cols={red:'#c22318',yellow:'#e3b21c',blue:'#1f5fbf'};for(const k in cols)out[k]=[]
  for(const k of pick){put(log[k]);mode='robot';draw();out.robot.push(cv.toDataURL());for(const n in cols){mode='brick';colour=rgb(cols[n]);draw();out[n].push(cv.toDataURL())}}
  mode='brick';colour=[1,1,1];gl.drawElements=(...a)=>{};for(const n in cols){colour=rgb(cols[n]);put(log[0]);draw();out[n][N-1]=cv.toDataURL()}   // last cell: the brick lying there, nothing in front of it
  gl.drawElements=real
  return {...res,out,first:pick.map(k=>log[k].held)}
}"""
def page(p):
    b=p.chromium.launch(executable_path="/home/pstecklein/.cache/ms-playwright/chromium_headless_shell-1255/chrome-headless-shell-linux64/chrome-headless-shell",args=["--use-gl=angle","--use-angle=vulkan","--enable-features=Vulkan","--ignore-gpu-blocklist"])
    g=b.new_page(viewport={'width':1200,'height':900},device_scale_factor=2);g.on('pageerror',lambda e:print('ERR',e))
    g.add_init_script("window.requestAnimationFrame=f=>1")
    g.route('**/rev-f-stage.js',lambda r:r.fulfill(body='',content_type='text/javascript'))
    g.goto('http://127.0.0.1:8137/rev-f-walk.html');g.wait_for_timeout(1500);return b,g
def pic(x): return Image.open(io.BytesIO(base64.b64decode(x.split(',')[1]))).convert('RGBA')
with sync_playwright() as p:
    b,g=page(p)
    if sys.argv[1]=='try':
        for q in range(4): print(json.dumps(g.evaluate(JS,[q,0,False])))
        b.close();sys.exit()
    Q,N=int(sys.argv[2]),int(sys.argv[3]);r=g.evaluate(JS,[Q,N,True]);b.close()
out=r.pop('out');held=r.pop('first');print(json.dumps(r));print('held in pictures',[i for i,h in enumerate(held) if h])
with ThreadPoolExecutor(4) as e: im={k:list(e.map(pic,v)) for k,v in out.items()}
bb=[f.getbbox() for k in im for f in im[k] if f.getbbox()]+[WALK]
K=256/(WALK[2]-WALK[0]);box=[min(x[0] for x in bb),min(x[1] for x in bb),max(x[2] for x in bb),max(x[3] for x in bb)]
FW,FH=round((box[2]-box[0])*K),round((box[3]-box[1])*K);COLS=8;ROWS=-(-N//COLS)
def sheet(fr):
    s=Image.new('RGBA',(FW*COLS,FH*ROWS))
    for i,f in enumerate(fr): s.paste(f.crop(box).resize((FW,FH),Image.LANCZOS),((i%COLS)*FW,(i//COLS)*FH))
    return s
import os
sh={k:sheet(v) for k,v in im.items()}
for k,s in sh.items():
    n=S+('pick.webp' if k=='robot' else f'pick-brick-{k}.webp');s.save(n,quality=82,method=6,alpha_quality=90);print(n.split('/')[-1],os.path.getsize(n)//1024,'KB')
w=WALK[2]-WALK[0];print('frame',FW,FH,'cols',COLS,'rows',ROWS,'| in walk widths: left',(box[0]-WALK[0])/w,'width',(box[2]-box[0])/w,'below',(box[3]-WALK[3])/w,'height',(box[3]-box[1])/w)
print('brick seen in pictures',[i for i,f in enumerate(im['red']) if f.crop(box).getbbox()])
v=Image.new('RGB',sh['robot'].size,(163,184,156));v.paste(sh['robot'],(0,0),sh['robot']);v.paste(sh['red'],(0,0),sh['red']);v.save(S+'pick_view.png')
