# carry path, balance, torque with the plain tray, bare claw
import sys,heapq; sys.path.insert(0,'.')
from sreach import *
import paddle as PD
tr=tm(plain_tray()); r=Rig(1,tr)
MASS=dict(hip=18,knee=18,foot=18,micro=13.5)
def w_c(m,n=''):
    v=m.volume/1000 if m.is_watertight else m.convex_hull.volume/3000
    return MASS.get(n,abs(v)*1.01),(m.center_mass if m.is_watertight else m.convex_hull.center_mass)
B0=[(60,np.array([-10,0,20.])),(62,np.array([0,0,25.])),w_c(tr)]
for n,m in STAT.items():
    if n.startswith(('hip','horn')) or n in('pan','lid','drawer'): B0.append(w_c(m,n.split('_')[0]))
def com(poses,load):
    P=list(B0)+[(load,np.array([0,0,50.]))]
    for leg,q in enumerate(poses):
        fr=frames(leg,*q)
        for n,(f,m) in K.PARTS.items():
            if f=='fixed' or (leg<2 and n in('shin','boot')) or (leg>1 and n in CLAW): continue
            w,c=w_c(m,n); P.append((w,(fr[f]@np.append(c,1))[:3]))
    M=sum(w for w,_ in P); return M,sum(w*c for w,c in P)/M
for belly in (25,35,41.4):
    t=np.degrees(np.arcsin((70-belly-KZ)/K.FEM)); s0=(45,t,t+90)
    f=[(frames(l,*s0)[2]@[70,0,0,1])[:2] for l in range(4)]
    print('belly',belly,'thigh %.0f'%t,'foot',f[0].round(),'knee arm mm %.0f'%(K.FEM*np.cos(t*D)))
    for nm,q in (('lifted',(45,t,t+40)),('drop',(35,110,-60))):
        for ld in (0,100):
            M,c=com([q,s0,s0,s0],ld); A,B,C=f[1],f[2],f[3]; n=np.array([-(B-A)[1],(B-A)[0]]); n/=np.linalg.norm(n); n*=np.sign(n@(C-A)); print('  ',nm,ld,'mass %.0f margin %.1f'%(M,n@(c[:2]-A)),end='')
    print('  knee kgcm trot %.2f'%(M/2000*K.FEM*np.cos(t*D)/10))
goals=[q for q in ((h,t,a) for h in (32,36,40) for t in range(72,125,4) for a in range(-100,-30,4)) if -40<(c:=r.brick_c(*q))[0]<38 and abs(c[1])<36 and c[2]<100 and not r.hits(*q,r.shut,True) and not any(r.hits(*q,o,False) for o in range(30,71,10))]
print('goals',len(goals)); 
belly=35; ok={}
def free(q):
    if q not in ok: ok[q]=0<=q[0]<=88 and -60<=q[1]<=125 and abs(q[2])<=100 and r.low(*q,skip=())>-belly-.1 and not r.hits(*q,r.shut,True)
    return ok[q]
G=min(goals,key=lambda g:abs(g[1]-90)+abs(g[2]+60)) ; print('goal',G,r.brick_c(*G).round())
st=[(G[0],t,t-s) for t in range(G[1]-160,G[1],4) for s in [0] ]
s0=None
for t in range(G[1]-132,G[1]-60,4):
    for a in range(G[2]+100,G[2]+200,4):
        q=(G[0],t,a); 
        if abs(t-a+90)<14 and r.low(*q,skip=())<-belly+6 and free(q): s0=q;break
    if s0: break
print('start',s0)
if s0:
    H=lambda q:sum(abs(x-y) for x,y in zip(q,G)); dist={s0:0};prev={};pq=[(H(s0),s0)];F=0
    while pq:
        _,q=heapq.heappop(pq)
        if q==G: F=1;break
        for i in range(3):
            for d in(-4,4):
                p=tuple(v+d*(k==i) for k,v in enumerate(q))
                if dist[q]+4<dist.get(p,1e9) and free(p): dist[p]=dist[q]+4;prev[p]=q;heapq.heappush(pq,(dist[p]+H(p),p))
    path=[q]
    while q in prev: q=prev[q];path.append(q)
    print('found',F,len(path),'nodes',len(ok),path[::-1][::5])
