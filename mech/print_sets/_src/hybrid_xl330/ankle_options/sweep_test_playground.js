// sweep into the drawer: sitting robot, front legs wipe the floor in front of the mouth. LIP=now|long|fence, MODE=single|pile
const LIP=process.env.LIP||'now',MODE=process.env.MODE||'single',END=LIP==='now'?78:98
{const old=solid.find(k=>k.on==='drawer'&&k.r[0]===61.5&&k.r[1]===78),fix=(k,r)=>{const g=span(...r);k.r=r;k.box.c=g.c;k.box.e=g.e;k.box.reach=Math.hypot(...g.e)}
 fix(old,[61.5,END-6,-40,40,0,1.6]);part('drawer',.35,0,[END-6,END,-40,40,0,.8])}                                   // bevelled front edge
const FENCE=[]
if(LIP==='fence'){FENCE.push(part('drawer',.35,0,[61.5,98,40,41.6,0,9]),part('drawer',.35,0,[61.5,98,-41.6,-40,0,9]))}
const T=+(process.env.THIGH||-46),P=+(process.env.PITCH||0)
let nan=0,bad=0,through=0
const clash=()=>{if(!sim.arm)return;const i=sim.arm.leg;for(const k of solid)if(Array.isArray(k.on)&&k.on[0]===i&&k.on[1]>=2)for(const f of FENCE)for(let x=63;x<98;x+=5)for(const z of [3,8]){const w=at(f.box.m,[x,(f.r[2]+f.r[3])/2,z]),l=back(k.box.m,w);if(l[0]>k.r[0]&&l[0]<k.r[1]&&l[1]>k.r[2]&&l[1]<k.r[3]&&l[2]>k.r[4]&&l[2]<k.r[5]){through++;return}}}
const tick=()=>{advance(TICK);world(TICK);clash();if(sim.bad.some(b=>b))bad++}
const run=s=>{for(let n=0;n<s*360;n++)tick()}
function arm(i,to,rate=70){const a=sim.arm.q.slice(),Tm=Math.max(.15,...a.map((v,k)=>Math.abs(to[k]-v)/rate));for(let n=0;n<=Tm*360;n++){const u=Math.min(1,n/(Tm*360));sim.arm.q=mix(a,to,u);tick()}}
function wipe(i){
 const from=sim.q[i].slice();sim.arm={leg:i,q:from.slice()}
 arm(i,[50,30,30,24]);arm(i,[50,T,T-P,24]);arm(i,[-60,T,T-P,24],45);arm(i,[-60,30,30,24]);arm(i,[from[0],30,30,24]);arm(i,from);sim.arm=null
}
function where(t){const c=centre(t),xs=t.bodies.flatMap(b=>b.balls.map(s=>physics.ball(b,s)));const b=bodyPose(),cs=Math.cos(b[2]*D),sn=Math.sin(b[2]*D),L=p=>[cs*(p[0]-b[0])+sn*(p[1]-b[1]),-sn*(p[0]-b[0])+cs*(p[1]-b[1]),p[2]-sim.h]
 const l=xs.map(L),m=L(c);if(!l.every(p=>p.every(Number.isFinite)))nan++
 const inTub=l.filter(p=>p[0]<61.5&&Math.abs(p[1])<49.5&&p[2]<36&&p[2]>-1).length,onLip=l.filter(p=>p[0]<END+1&&Math.abs(p[1])<41&&p[2]<36&&p[2]>-1).length
 return {x:Math.round(m[0]),y:Math.round(m[1]),z:Math.round(m[2]),at:inTub>l.length*.6?'tub':inTub+onLip>=l.length*.75?'lip':'out'}}
function trial(place,rounds){
 Object.assign(set,{gait:'Trot',speed:0,dir:0,turn:0,rate:1.5,step:14,height:34,stance:0});reset();physics.clear();things.length=0;place();placeSolids();for(const k of solid)k.box.mp=k.box.m
 set.height=0.3;set.stance=20;run(3)
 for(let r=0;r<rounds;r++){wipe(0);wipe(1)}
 run(.5);const sat=things.map(where)
 set.height=34;set.stance=0;run(3);const stood=things.map(where)
 set.speed=40;run(5);set.speed=0;set.turn=30;run(4);set.turn=0;run(1);const walked=things.map(where)
 return {sat,stood,walked}
}
const count=(l,k)=>l.filter(w=>w.at===k).length
if(MODE==='single'){
 const tot={sat:{tub:0,lip:0,out:0},stood:{tub:0,lip:0,out:0},walked:{tub:0,lip:0,out:0}},rows=[]
 for(const bx of [106,116,126])for(const by of [-20,0,20])for(const yaw of [0,90]){
  const r=trial(()=>addBrick(bx,by,4.8,yaw,0),+(process.env.ROUNDS||2))
  for(const k in tot)tot[k][r[k][0].at]++
  rows.push(`${bx},${by},${yaw}: ${r.sat[0].at}@${r.sat[0].x},${r.sat[0].y} -> ${r.stood[0].at} -> ${r.walked[0].at}`)}
 console.log(LIP,'thigh',T,'pitch',P,'| after sweeping',JSON.stringify(tot.sat),'| after standing up',JSON.stringify(tot.stood),'| after walking',JSON.stringify(tot.walked),'nan',nan,'bad',bad,'ticks with the leg inside a fence',through)
 if(process.env.ROWS)console.log(rows.join('\n'))
}else{
 for(const sd of [1,2,3,4]){seed=sd*77
  const r=trial(()=>{for(let n=0;n<5;n++)addBrick(104+rnd()*36,(rnd()*2-1)*45,4.8+n*.01,rnd()*360,n);addSock(118+rnd()*14,(rnd()*2-1)*20,8,rnd()*360,0)},3)
  console.log(LIP,'pile',sd,'swept',['tub','lip','out'].map(k=>k+' '+count(r.sat,k)).join(', '),'| stood',['tub','lip','out'].map(k=>k+' '+count(r.stood,k)).join(', '),'| walked',['tub','lip','out'].map(k=>k+' '+count(r.walked,k)).join(', '),'nan',nan)}
}
