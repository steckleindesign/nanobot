import sys; sys.path.insert(0,'.')
import mitsuba as mi; mi.set_variant('llvm_ad_rgb' if 'llvm_ad_rgb' in mi.variants() and len(sys.argv)>3 else 'scalar_rgb')
from reach import *; import build,paddle as PD, tempfile, os
fin,view=int(sys.argv[1]),sys.argv[2]
def tm(s): v,f=s.val().tessellate(.1); return trimesh.Trimesh([p.toTuple() for p in v],f,process=False)
col=lambda n:(np.array([int(next(m for m in DATA['meshes'] if m[0]==n)[1+fin].lstrip('#')[i:i+2],16)/255 for i in(0,2,4)])**2.2).tolist()
pose={'stand':[(45,13.8,103.8,30)]*2+[(45,-13.8,76.2,0)]*2,'drop':[(40,92,-32,45),(45,13.8,103.8,30)]+[(45,-13.8,76.2,0)]*2,'sweep':[(-55,3,0,24),(75,3,0,24),(45,10,10,0),(45,10,10,0)]}[view]
z0={'stand':41.4,'drop':41.4,'sweep':0}[view]
items=[]
repl={'traywide':tm(build.TR.tray(build.FLARE)),'drawer':tm(build.drawer())}
for j in range(14):
    n=NAMES[ids[j]]; 
    if n=='linerwide': continue
    items.append((n,repl.get(n) or mesh(j,W0[j])))
start=[16,31,46,56]; fx=[14,15,29,30,44,45,54,55]
for j in fx: items.append((NAMES[ids[j]],mesh(j,W0[j])))
pm=tm(PD.paddle())
for leg,(a,b) in enumerate(((16,29),(31,44),(46,54),(56,64))):
    F0=frames(leg,*P0['angles'][leg][:3]); F1=frames(leg,*pose[leg][:3]); my=np.diag([1,-1 if leg==1 else 1,1,1.])
    for j in range(a,b):
        n=NAMES[ids[j]]; f=0 if n in('coxa','knee','horn_knee') else 1 if n in('link','foot','horn_foot') else 2
        loc=np.linalg.inv(F0[f])@W0[j]; m=mesh(j,loc)
        if n=='cap': m=pm.copy(); m.apply_transform(my)
        elif n in('cshin','shoe','micro','finger','fpad'): m.apply_transform(np.diag([1,1,-1,1.]))
        if n in('finger','fpad'): m.apply_transform(openby(pose[leg][3],-1))
        m.apply_transform(F1[f]); items.append((n,m))
def brick(c,rot=0): b=trimesh.creation.box((15.8,31.8,9.6)); b.apply_transform(trimesh.transformations.rotation_matrix(rot,(0,0,1))); b.apply_translation(c); return b
if view=='drop': items+= [('B',brick((68,56,72),.7)),('B2',brick((0,10,49),.4)),('B2',brick((-30,-20,49),1.4))]
if view=='sweep': items+=[('B',brick((86,-8,4.8+0),-.4)),('B2',brick((30,20,6.5),.4))]
td=tempfile.mkdtemp(); sc={'type':'scene','integrator':{'type':'path','max_depth':5},'e':{'type':'constant','radiance':{'type':'rgb','value':[.75,.74,.72]}},
 'k':{'type':'rectangle','to_world':mi.ScalarTransform4f().look_at(origin=[250,-300,600],target=[0,0,0],up=[0,0,1]).scale(160),'emitter':{'type':'area','radiance':{'type':'rgb','value':[5,4.9,4.6]}}},
 'f':{'type':'rectangle','to_world':mi.ScalarTransform4f().translate([0,0,-z0-.2]).scale(3000),'b':{'type':'diffuse','reflectance':{'type':'rgb','value':[.72,.70,.67]}}}}
org,tg,fov={'stand':((520,-330,330),(5,0,12),36),'drop':((330,470,330),(25,20,35),33),'sweep':((470,60,420),(50,0,5),36)}[view]
sc['s']={'type':'perspective','fov':fov,'to_world':mi.ScalarTransform4f().look_at(origin=list(org),target=list(tg),up=[0,0,1]),'film':{'type':'hdrfilm','width':900,'height':640},'sampler':{'type':'independent','sample_count':64}}
for i,(n,m) in enumerate(items):
    p=f'{td}/{i}.ply'; m=trimesh.Trimesh(m.triangles.reshape(-1,3),np.arange(len(m.faces)*3).reshape(-1,3),process=False); m.export(p)
    c={'B':[.6,.03,.02],'B2':[.75,.42,.03]}.get(n) or col(n)
    sc[f'm{i}']={'type':'ply','filename':p,'face_normals':True,'b':{'type':'twosided','x':{'type':'plastic' if n[0]=='B' else 'diffuse',('diffuse_reflectance' if n[0]=='B' else 'reflectance'):{'type':'rgb','value':c}}}}
mi.util.write_bitmap(os.environ['OUTDIR']+f'/r_{view}_{fin}.png',mi.render(mi.load_dict(sc)))
