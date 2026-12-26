# pouch sweep: args  off x0 x1 (0 = bare claw) 
import sys; sys.path.insert(0,'.')
from sreach import *
import paddle as PD, shapely.geometry as sg
from shapely.affinity import translate
from shapely.ops import unary_union
off,x0,x1=map(float,sys.argv[1:4]); cap=tm(PD.paddle(off,x0,x1)) if off else None
TR_=sys.argv[4]
m=STAT['lid']
if TR_=='none': STAT.pop('lid')
elif float(TR_)>0:
    q=m
    for sx in(1,-1):
        for sy in(1,-1):
            c=trimesh.creation.cylinder(float(TR_),60,sections=64); c.apply_translation((sx*HX,sy*HY,50)); q=trimesh.boolean.difference([q,c],engine='manifold')
    STAT['lid']=q; print('trim',TR_,'lid volume',round(m.volume),'->',round(q.volume))
r=Rig(1,tm(plain_tray()),cap); print('ARGS',sys.argv[1:],'stance',[r.hits(45,t,t+90,24,False) for t in (-10,-23,-32)])
def hipmin(t,a,op=24):
    m=None
    for h in range(50,-91,-5):
        if r.hits(h,t,a,op,False): break
        m=h
    return m
def slab(t,a):
    fr=frames(0,0,t,a); out=[]
    for n,(f,m) in r.L.items():
        if n=='brick' or f==0: continue
        q=m.copy(); 
        if n in('finger','fpad'): q.apply_transform(openby(24,-1))
        q.apply_transform(fr[f]); q=q.slice_plane((0,0,9.0),(0,0,-1))
        if len(q.vertices)>3:
            for c in q.split(only_watertight=False): out.append(sg.MultiPoint(c.vertices[:,:2]-[HX,HY]).convex_hull)
    return unary_union(out)
def sim(P0,hm,bx,by,l,side):
    w,d=(15.8,31.8) if l==0 else (31.8,15.8); B=sg.box(bx-w/2,by-d/2,bx+w/2,by+d/2)
    P0c=np.array(P0.convex_hull.exterior.coords) if 0 else None
    parts=[np.array(g.exterior.coords) for g in (P0.geoms if hasattr(P0,'geoms') else [P0])]
    for h in np.arange(50,hm-.1,-1.):
        c,s=np.cos(h*D),np.sin(h*D); R_=np.array([[c,-s],[s,c]]); n=np.array([s,-c])*1.
        for p in parts:
            q=p@R_.T+[HX,HY]; nn=n.copy()
            if side<0: q=q*[1,-1]; nn=nn*[1,-1]
            Q=sg.Polygon(q).buffer(0); k=0
            while B.intersection(Q).area>.3 and k<80: B=translate(B,*(nn*.5)); k+=1
    return B
for t in (-52,-49,-46):
    for sh in (0,-4):
        a=t-sh; lo=r.low(0,t,a)
        if lo<0.3: continue
        hm=hipmin(t,a)
        if hm is None: print(t,sh,'blocked',r.hits(50,t,a,24,False)); continue
        P=slab(t,a); ok=0;res=[]
        for bx in (85,95,105):
            for by in (-15,0,15):
                for l in (0,1):
                    B=min((sim(P,hm,bx,by,l,s_) for s_ in (1,-1)),key=lambda q:q.centroid.x)
                    i=B.centroid.x<74 and max(abs(B.bounds[1]),abs(B.bounds[3]))<50; ok+=i; res.append(round(B.centroid.x))
        print('thigh',t,'shin',sh,'low %.1f'%lo,'hip to',hm,'stops:',sorted({p for x in r.hits(hm-5,t,a,24,False) for p in x})[:6],'IN',ok,'/18',res,flush=True)
