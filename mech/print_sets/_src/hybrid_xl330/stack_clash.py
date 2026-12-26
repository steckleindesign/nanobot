import sys; sys.path.insert(0,'.')
from sreach import *
import paddle as PD
r=Rig(1,tm(plain_tray()),None)
m=trimesh.collision.CollisionManager(); [m.add_object(n,STAT[n]) for n in STAT if n.startswith(('hip','horn_hip'))]
b=R.cm({n:STAT[n] for n in STAT if not n.startswith(('hip','horn_hip'))}|{'tray':tm(plain_tray())})
print('hip servo vs body',sorted(tuple(sorted(x)) for x in b.in_collision_other(m,return_names=True)[1]))
for n in('hip_0',):
    for q in ('pan','lid'):
        try: i=trimesh.boolean.intersection([STAT[n],STAT[q]],engine='manifold'); print(n,q,'overlap mm3',round(i.volume,1),i.bounds.round(1).tolist() if len(i.vertices) else '')
        except Exception as e: print(q,e)
print('gait clashes',[(h,t,r.hits(h,t,t+90+s,24,False)) for h in (15,30,45,60,75) for t in (-45,-32,-20,-5,10) for s in (-10,0,10) if r.hits(h,t,t+90+s,24,False)][:6])
print('hip swing',[h for h in range(-90,111,5) if not r.hits(h,-32,58,24,False)])
g=trimesh.collision.CollisionManager()
bad=[]
sc=R.cm(dict(STAT,tray=tm(plain_tray())))
for h in range(0,96,5):
    for t in (-45,-32,-20,-5):
        fr=frames(2,h,t,t+90)
        for n,(f,mm) in K.PARTS.items():
            if f=='fixed' or n in CLAW: continue
            hit,names=sc.in_collision_single(mm,fr[f],return_names=True); names={x for x in names if not(n=='coxa' and x.startswith('horn_hip'))}
            if names: bad.append((h,t,n,tuple(names)))
print('rear leg clashes',len(bad),sorted({(x[0],x[2])+x[3] for x in bad})[:8])
print('top of leg above belly',max((mm.vertices@frames(0,45,-32,58)[f][2,:3]+frames(0,45,-32,58)[f][2,3]).max() for n,(f,mm) in K.PARTS.items() if f in(0,1)))

import sys as _s; _s.path[:0]=[str(K.HERE.parent/'boards_on_edge_xl330'),str(K.HERE.parent/'base_xl330')]
import base_xl330 as b
pl=tm(b.plug_hip()); m0=pl.copy(); m0.apply_transform(T(HX,HY,HB)); print('lead keep-out',m0.bounds.round(1).tolist(),'mirrored hits:',end=' ')
for my in (1,-1):
    m=pl.copy(); m.apply_transform(np.diag([1,my,1,1.])); m.apply_transform(T(HX,HY,HB)); print(my,sc.in_collision_single(m,return_names=True)[1],[round(trimesh.boolean.intersection([m,STAT['pan']],engine='manifold').volume,1)],end=' ')
    bad=[h for h in range(-40,91,10) for n in('coxa','link','cshin') if (lambda C:(C.add_object('a',K.PARTS[n][1],frames(0,h,-32,58)[K.PARTS[n][0]]),C.in_collision_single(m))[1])(trimesh.collision.CollisionManager())]
    print('coxa/leg touches lead at hip',sorted(set(bad)))
