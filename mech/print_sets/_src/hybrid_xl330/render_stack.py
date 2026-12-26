import sys; sys.path.insert(0,'.')
import mitsuba as mi; mi.set_variant('scalar_rgb')
from sreach import *; import kin, build,paddle as PD, tempfile, os
from reach import mesh,W0,ids,P0

fin,view=int(sys.argv[1]),sys.argv[2]
def tm(s): v,f=s.val().tessellate(.1); return trimesh.Trimesh([p.toTuple() for p in v],f,process=False)
HAVE={m[0] for m in DATA['meshes']}; ALT={'shin':'cshin','boot':'shoe'}
col=lambda n:(lambda n:(np.array([int(next(m for m in DATA['meshes'] if m[0]==n)[1+fin].lstrip('#')[i:i+2],16)/255 for i in(0,2,4)])**2.2).tolist())(n if n in HAVE else ALT.get(n,'link'))
_t=-32.3; _s=(45,_t,_t+90,24)
pose={'stand':[_s]*4,'drop':[(32,100,-68,60)]+[_s]*3,'inside':[_s]*4,'sweep':[(-45,-46,-46,24),(75,-46,-46,24),(45,-46,20,0),(45,-46,20,0)]}[view]
z0={'stand':41.4,'drop':41.4,'sweep':0,'inside':41.4}[view]
items=[]
import cadquery as cq
_c=lambda n:tm(cq.importers.importStep(str(K.HERE.parents[1]/'hybrid_xl330'/(n+'.step'))))
def cu(x0,x1,y0,y1,z0,z1): m=trimesh.creation.box((x1-x0,y1-y0,z1-z0)); m.apply_translation(((x0+x1)/2,(y0+y1)/2,(z0+z1)/2)); return m
OPEN=view=='inside'
items+=[('pan',_c('pan')),('drawer',_c('drawer'))]+([] if OPEN else [('monolid',_c('lid')),('traywide',_c('tray'))])
items+=[] if not OPEN else [('PCB',cu(-60,-8,-36,36,6,7.6)),('CHIP',cu(-45,-25,-10,10,7.6,9.6)),('CHIP',cu(-58,-48,-30,-14,7.6,17)),('CHIP',cu(-20,-12,16,30,7.6,13)),
 ('PI',cu(-47,-17,-32.5,32.5,30.2,31.2)),('CHIP',cu(-39,-25,-7,7,28.2,30.2)),('RIB',cu(-26,53.4,-5.8,5.8,38.6,39.2)),('RIB',cu(-38,-26,-40,5.8,38.6,39.2)),('RIB',cu(-38,-26,-40.4,-39.8,30.4,39.2)),('RIB',cu(-38,-26,-40.4,-32,30.2,30.8)),('RIB',cu(52.8,53.4,-5.8,5.8,38.6,42.5))]
for j in range(14):
    n=NAMES[ids[j]]
    if n in('cam_tool','lens','rim'): m=mesh(j,W0[j]); items.append((n,m))
pm=K.PARTS['cap'][1].copy(); pm.apply_transform(np.diag([1,1,-1,1.]))
for leg in range(4):
    fr=frames(leg,*pose[leg][:3]); hm=T((1,1,-1,-1)[leg]*HX,(1,-1,1,-1)[leg]*HY,HB)@RZ((0,0,180,180)[leg])
    for n,(f,m) in K.PARTS.items():
        if (leg<2 and n in('shin','boot')) or (leg>1 and n in CLAW): continue
        m=m.copy()
        if n=='cap': m=pm.copy()
        elif n in CLAW: m.apply_transform(np.diag([1,1,-1,1.]))
        if n in('finger','fpad'): m.apply_transform(openby(pose[leg][3],-1))
        if leg in(1,2): m.apply_transform(np.diag([1,-1,1,1.]))
        m.apply_transform(hm if f=='fixed' else fr[f]); items.append((n,m))
def brick(c,rot=0): b=trimesh.creation.box((15.8,31.8,9.6)); b.apply_transform(trimesh.transformations.rotation_matrix(rot,(0,0,1))); b.apply_translation(c); return b
if view=='drop': items+= [('B',brick((20,24,52),.7)),('B2',brick((0,-20,49),.4)),('B2',brick((-32,14,49),1.4))]
if view=='sweep': items+=[('B',brick((86,-8,4.8+0),-.4)),('B2',brick((30,20,6.5),.4))]
td=tempfile.mkdtemp(); sc={'type':'scene','integrator':{'type':'path','max_depth':5},'e':{'type':'constant','radiance':{'type':'rgb','value':[.75,.74,.72]}},
 'k':{'type':'rectangle','to_world':mi.ScalarTransform4f().look_at(origin=[250,-300,600],target=[0,0,0],up=[0,0,1]).scale(160),'emitter':{'type':'area','radiance':{'type':'rgb','value':[5,4.9,4.6]}}},
 'f':{'type':'rectangle','to_world':mi.ScalarTransform4f().translate([0,0,-z0-.2]).scale(3000),'b':{'type':'diffuse','reflectance':{'type':'rgb','value':[.72,.70,.67]}}}}
org,tg,fov={'stand':((520,-330,330),(5,0,12),36),'drop':((330,470,330),(25,20,35),33),'inside':((380,-150,480),(0,0,10),30),'sweep':((470,60,420),(50,0,5),36)}[view]
sc['s']={'type':'perspective','fov':fov,'to_world':mi.ScalarTransform4f().look_at(origin=list(org),target=list(tg),up=[0,0,1]),'film':{'type':'hdrfilm','width':900,'height':640},'sampler':{'type':'independent','sample_count':64}}
for i,(n,m) in enumerate(items):
    p=f'{td}/{i}.ply'; m=trimesh.Trimesh(m.triangles.reshape(-1,3),np.arange(len(m.faces)*3).reshape(-1,3),process=False); m.export(p)
    c={'B':[.6,.03,.02],'B2':[.75,.42,.03],'PCB':[.02,.13,.05],'PI':[.02,.12,.4],'CHIP':[.02,.02,.02],'RIB':[.85,.8,.65],'bracket_':col('monolid')}.get(n) or col(n)
    sc[f'm{i}']={'type':'ply','filename':p,'face_normals':True,'b':{'type':'twosided','x':{'type':'plastic' if n in('B','B2') else 'diffuse',('diffuse_reflectance' if n in('B','B2') else 'reflectance'):{'type':'rgb','value':c}}}}
mi.util.write_bitmap(os.environ['OUTDIR']+f'/q_{view}_{fin}.png',mi.render(mi.load_dict(sc)))
