"""Build the editable teaching floor in Blender 4.5, in world metres."""
import bpy, bmesh, math, sys, struct, json
from pathlib import Path
from mathutils import Vector
from math import sin, cos, pi
from collections import defaultdict

root = Path(__file__).resolve().parents[1]
out = root/'scenes'
tmp = Path(sys.argv[sys.argv.index('--')+1])
bpy.ops.wm.read_factory_settings(use_empty=True)
scene = bpy.context.scene
scene.unit_settings.system='METRIC'
bpy.ops.wm.obj_import(filepath=str(out/'zhiyi_building.obj'),forward_axis='Y',up_axis='Z',
                      use_split_objects=True,use_split_groups=False)
print('Imported',list(bpy.data.objects.keys()),flush=True)
H=2.94
collections={}
def put(obj,name):
    if name not in collections:
        collections[name]=bpy.data.collections.new(name)
        scene.collection.children.link(collections[name])
    for old in list(obj.users_collection): old.objects.unlink(obj)
    collections[name].objects.link(obj)

# Subtract the connecting passage from every affected triangle, preserving
# the original face material and interpolating UVs on the new cut edges.
def split(poly,i,lim,s):
    inside,outside=[],[]
    a=poly[-1]
    for b in poly:
        da,db=(a[i]-lim)*s,(b[i]-lim)*s
        if (da<0)!=(db<0):
            t=da/(da-db)
            q=tuple(x+(y-x)*t for x,y in zip(a,b))
            inside.append(q)
            outside.append(q)
        (outside if db<0 else inside).append(b)
        a=b
    return inside,outside

def trim(obj):
    bm=bmesh.new()
    bm.from_mesh(obj.data)
    uv=bm.loops.layers.uv.active
    removed=[]
    patches=[]
    for f in bm.faces:
        pts=[v.co for v in f.verts]
        lo,hi=zip(*[(min(p[i] for p in pts),max(p[i] for p in pts)) for i in range(3)])
        # Remove the freestanding exhibition partition, its pictures and
        # original seating from the new classroom interiors.
        if lo[0]>-36.6 and hi[0]<-5 and lo[1]>3.6 and hi[1]<13.2 and hi[2]<10 and lo[2]>-.25:
            removed.append(f)
            continue
        if hi[0]<-5.1 or lo[0]>.1 or hi[1]<3.6 or lo[1]>7.4 or hi[2]<-.02 or lo[2]>H+.01: continue
        poly=[(*l.vert.co,*l[uv].uv) for l in f.loops]
        for axis,limit,sign in [(0,-5.1,1),(0,.1,-1),(1,3.6,1),(1,7.4,-1),(2,-.02,1),(2,H+.01,-1)]:
            if not poly: break
            poly,fragment=split(poly,axis,limit,sign)
            if len(fragment)>=3: patches.append((fragment,f.material_index))
        removed.append(f)
    bmesh.ops.delete(bm,geom=removed,context='FACES')
    new=[]
    for poly,mat in patches:
        vs=[bm.verts.new(p[:3]) for p in poly]
        new.extend(vs)
        f=bm.faces.new(vs)
        f.material_index=mat
        for loop,p in zip(f.loops,poly): loop[uv].uv=p[3:]
    if new: bmesh.ops.remove_doubles(bm,verts=new,dist=.00001)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()
    print(obj.name,len(removed),'affected faces',flush=True)

for ob in list(scene.objects):
    put(ob,'00 Original shell')
    if ob.name in ('zhiyi_structure','zhiyi_glass'): trim(ob)

# Geometry is grouped by room and trade to keep the outliner editable.
palette=dict(wall='f5f0e5',trim='334851',oak='c28a57',maple='e5bb84',iron='424b51',
             teal='176562',mint='91c5b4',gold='eeac42',felt='285252',black='171d25',
             ivory='fff9e6',rust='ba6041',plum='663d51',grey='71848d',blue='274966',
             foam='343644',ridge='565669',light='fff6dd',brass='ce9956',red='c74d30')
mats={}
for key,hx in palette.items():
    rgb=tuple((int(hx[i:i+2],16)/255)**2.2 for i in (0,2,4))
    m=bpy.data.materials.new(key)
    m.diffuse_color=(*rgb,1)
    m.use_nodes=True
    bs=m.node_tree.nodes.get('Principled BSDF')
    bs.inputs['Base Color'].default_value=(*rgb,1)
    bs.inputs['Roughness'].default_value=.27 if key in ('black','brass') else .64
    if key=='light':
        bs.inputs['Emission Color'].default_value=(*rgb,1)
        bs.inputs['Emission Strength'].default_value=9
    mats[key]=m

groups=defaultdict(lambda:[[],[],[]])
room='01 Corridor'
def shape(pts,faces,mat,part):
    vertices,polys,colors=groups[room,part]
    n=len(vertices)
    vertices.extend(pts)
    polys.extend(tuple(n+i for i in f) for f in faces)
    colors.extend([mat]*len(faces))

def box(x,y,z,w,d,h,mat,part='Fittings',rot=0):
    a,b=cos(rot),sin(rot)
    pts=[(x+a*i*w/2-b*j*d/2,y+b*i*w/2+a*j*d/2,z+k*h/2)
         for k in (-1,1) for i,j in [(-1,-1),(1,-1),(1,1),(-1,1)]]
    shape(pts,[(3,2,1,0),(4,5,6,7),(0,1,5,4),(1,2,6,5),(2,3,7,6),(3,0,4,7)],mat,part)

def tube(a,b,r,mat,part='Fittings',n=12):
    a,b=Vector(a),Vector(b)
    v=(b-a).normalized()
    u=v.orthogonal().normalized()
    w=v.cross(u)
    pts=[tuple(c+r*(u*cos(2*pi*i/n)+w*sin(2*pi*i/n))) for c in (a,b) for i in range(n)]
    faces=[tuple(reversed(range(n))),tuple(range(n,n*2))]
    faces.extend((i,(i+1)%n,n+(i+1)%n,n+i) for i in range(n))
    shape(pts,faces,mat,part)

def wall(x1,y1,x2,y2,mat='wall'):
    box((x1+x2)/2,(y1+y2)/2,H/2,abs(x2-x1) or .16,abs(y2-y1) or .16,H,mat,'Walls')

doors={}
def entry(a,b,y,x,width,accent,code,side):
    # Structural opening includes two 8 cm jambs. Finished clear height 2.22.
    half=width/2+.08
    wall(a,y,x-half,y)
    wall(x+half,y,b,y)
    box(x,y,(H+2.3)/2,half*2,.16,H-2.3,'wall','Walls')
    for s in (-1,1):
        box(x+s*(half-.04),y,1.11,.08,.23,2.22,accent,'Frames')
    box(x,y,2.26,half*2,.23,.08,accent,'Frames')
    box(x,y-side*.09,2.58,.99,.035,.36,accent,'Frames')
    text(code,(x,y-side*.113,2.58),side)
    doors[code]=[x,y,width,side]

def text(code,pos,side):
    curve=bpy.data.curves.new(code,'FONT')
    curve.body=code
    curve.align_x='CENTER'
    curve.align_y='CENTER'
    curve.size=.215
    curve.extrude=.003
    curve.materials.append(mats['ivory'])
    obj=bpy.data.objects.new(code,curve)
    put(obj,room)
    obj.location=pos
    obj.rotation_euler=(pi/2,0,0 if side==1 else pi)

# The original elevated entrance deck starts at 3.008 m underneath.
# The new ceiling sits below it and leaves the upper storey intact.
for x,y,w,d in [(-20.736,5.6,32.2,32.04),(16.16,.64,33.16,34.76),(-2.52,5.5,4.3,3.8)]:
    box(x,y,H+.029,w,d,.058,'wall','Ceiling')
box(-2.5,5.5,-.08,5.2,3.8,.16,'grey','Passage')
for y in [3.65,7.35]:
    box(-2.5,y,H/2,4.48,.10,H,'teal','Passage')
    box(-2.5,y+(.059 if y<5 else -.059),1.05,4.45,.018,.085,'gold','Passage')
for x in [-4.91,-.08]:
    for y in [3.81,7.19]:
        box(x,y,1.32,.19,.22,2.64,'teal','Passage')
    box(x,5.5,2.79,.19,3.6,.30,'teal','Passage')
for i in range(17):
    box(-34+i*4,5.5,H-.026,2.8,.19,.052,'light','Lighting')

def lights(x,y,nx,ny,dx=3,dy=3):
    for i in range(nx):
        for j in range(ny):
            box(x+dx*(i-(nx-1)/2),y+dy*(j-(ny-1)/2),H-.026,1.52,.28,.052,'light','Lighting')

def chair(x,y,s,finish='teal'):
    box(x,y,.454,.46,.435,.05,finish,'Chairs')
    box(x,y-s*.19,.742,.46,.041,.225,finish,'Chairs')
    for i in (-1,1):
        for j in (-1,1):
            h=.75 if j<0 else .43
            box(x+.184*i,y+s*.171*j,h/2,.032,.032,h,'iron','Chairs')

def desk(x,y,s,w=.91,d=.57):
    box(x,y,.739,w,d,.052,'maple','Desks')
    box(x,y+s*(d/2-.064),.57,w-.1,.035,.26,'oak','Desks')
    for i in (-1,1):
        for j in (-1,1):
            box(x+i*(w/2-.072),y+j*(d/2-.055),.357,.042,.042,.714,'iron','Desks')

# West teaching rooms, front boards face the students.
for i,(a,b,y,z,s) in enumerate([(-36.82,-26.1,7.3,21.6,1),(-26.1,-15.4,7.3,21.6,1),
    (-15.4,-4.65,7.3,21.6,1),(-36.82,-23.8,3.7,-10.4,-1)]):
    code=f'A10{i+1}'
    room=code+' Design classroom'
    x=(a+b)/2
    entry(a,b,y,a+1.32,1.19,'teal',code,s)
    if i!=2: wall(b,y,b,z)
    lights(x,(y+z)/2,3,4,3.12,3.25)
    for j in range(6):
        for k in range(7):
            u=x+(j-2.5)*1.18+(-.39 if j<3 else .39)
            v=y+s*(2.1+k*1.46)
            desk(u,v,s)
            chair(u,v-s*.55,s)
    board=z-s*.54
    box(x,board,1.56,5.8,.14,1.65,'oak')
    box(x,board-s*.08,1.56,5.65,.035,1.51,'felt')
    box(x,board-s*.122,.8,5.65,.14,.04,'maple')
    desk(x,z-s*1.88,-s,1.9,.74)
    for p in (-1,1):
        box(x+p*3.28,board,2.03,.36,.26,.62,'iron')
    for j in range(5):
        box(x,board-s*.101,1.33+j*.115,2.3,.009,.009,'mint','Details')

    # Colour study panels on the classroom side wall.
    if i!=2:
        for j,key in enumerate(['rust','teal','gold','plum']):
            cy=y+s*(3.6+j*2.13)
            box(b-.105,cy,1.67,.048,1.4,1.56,'oak','Gallery')
            box(b-.137,cy,1.67,.021,1.32,1.48,'ivory','Gallery')
            box(b-.155,cy-.13,1.61,.02,.68,.93,key,'Gallery')
            tube((b-.17,cy+.18,1.89),(b-.19,cy+.18,1.89),.266,'blue' if j!=1 else 'gold','Gallery',32)

# South west foyer retains the original entrance, with display plinths.
room='02 Entrance gallery'
lights(-14,-3.4,4,3,4,4)
for x in [-21,-9]:
    for y in [-6,-1]:
        box(x,y,.46,1.1,1.1,.92,'wall')
        box(x,y,1.23,.52,.52,.62,'rust',rot=.5)
        box(x,y,1.68,.37,.37,.28,'gold',rot=.94)
    box(x,2,.41,3.6,.56,.12,'oak')
    for dx in [-1.4,1.4]: box(x+dx,2,.18,.12,.48,.36,'iron')

def piano(x,y):
    part='Upright piano'
    def p(dx,dy,z,w,d,h,m='black'):
        box(x+dx,y+dy,z,w,d,h,m,part)
    p(0,.17,.645,1.52,.36,1.29)
    p(0,.11,1.314,1.58,.49,.048)
    p(0,-.17,.709,1.48,.36,.094)
    p(0,-.035,.97,1.36,.021,.018,'brass')
    p(0,-.11,.894,.76,.14,.041)
    p(0,-.062,1.068,.73,.026,.32,'iron')
    for side in (-1,1):
        p(.14*side,-.084,1.087,.267,.008,.338,'ivory')
        for row in range(4):
            for line in range(5):
                p(.14*side,-.089,1.201-.073*row-.006*line,.208,.002,.0015,'grey')
    for i in range(52):
        dx=(i-25.5)*.02345
        p(dx,-.223,.773,.0225,.22,.034,'ivory')
        if i<51 and i%7 in (0,2,3,5,6):
            p(dx+.01172,-.175,.804,.0134,.126,.038)
    for s in (-1,1):
        p(s*.691,-.17,.754,.11,.39,.191)
        p(s*.688,-.266,.335,.088,.082,.67)
        p(s*.69,-.03,.048,.13,.69,.096)
        p(s*.69,-.272,.121,.094,.093,.025,'brass')
        for j in (-1,1): p(s*.299,-.91+j*.129,.215,.052,.049,.43)
    p(0,-.91,.46,.72,.37,.102,'plum')
    for j in (-1,0,1): p(.082*j,-.122,.078,.046,.228,.028,'brass')

def stand(x,y):
    for i in range(3):
        a=i*2*pi/3
        tube((x,y,.22),(x+.32*cos(a),y+.32*sin(a),.025),.019,'iron')
    tube((x,y,.12),(x,y,1.23),.018,'iron')
    box(x,y,1.21,.52,.036,.326,'iron')
    box(x,y-.047,1.05,.535,.12,.028,'iron')
    box(x,y-.022,1.21,.42,.009,.28,'ivory')

def slats(x,y,n):
    box(x,y,1.43,n*.108,.084,2.64,'black','Diffusers')
    for i in range(n):
        box(x+(i-(n-1)/2)*.108,y-.065,1.43,.067,.054,2.64,'oak','Diffusers')

for i,(a,b) in enumerate(zip([-.40,7.9,16.16,24.42],[7.9,16.16,24.42,32.72])):
    code=f'P10{i+1}'
    room=code+' Piano studio'
    x=(a+b)/2
    entry(a,b,7.3,a+1.47,1.10,'rust',code,1)
    if i<3: wall(b,7.3,b,18)
    lights(x,12.62,2,3,3.8,3.2)
    slats(x,17.49,52)
    piano(x,16.89)
    stand(x+1.94,15.32)
    chair(x+1.94,14.43,1,'rust')
    for j in range(4):
        box(b-.175,8.91+j*2.12,1.54,.14,1.41,1.91,'plum' if j%2 else 'rust','Absorbers')
    box(x,15.77,.009,4.85,3.83,.018,'grey','Rugs')
    box(x,8.03,.53,3,.56,1.06,'oak')
    box(x,8.03,1.084,3.06,.6,.048,'maple')

# Staggered ribbed foam panels on three sides, with alternating rib direction.
def vocal(x,y):
    for i in range(6):
        for j in range(3):
            u=x+(i-2.5)*.925
            v=.56+j*.904
            box(u,y,v,.912,.10,.889,'foam','Acoustic foam')
            for k in range(8):
                q=(k-3.5)*.111
                odd=(i+j)%2
                box(u+(q if odd else 0),y+.078,v+(0 if odd else q),
                    .063 if odd else .88,.067,.86 if odd else .063,'ridge','Acoustic foam')
    # Condenser mic, boom, pop filter and a three-legged base.
    for i in range(3):
        a=i*2*pi/3
        tube((x,-1.55,.19),(x+.42*cos(a),-1.55+.42*sin(a),.02),.018,'black')
    tube((x,-1.55,.12),(x,-1.55,1.36),.021,'black')
    tube((x,-1.77,1.22),(x,-1.08,1.56),.018,'iron')
    tube((x,-1.08,1.48),(x,-1.08,1.69),.048,'brass')
    tube((x,-1.08,1.63),(x,-1.08,1.73),.052,'grey')
    tube((x,-.95,1.62),(x,-.93,1.62),.093,'black',n=24)
    tube((x,-.94,1.57),(x,-1.10,1.48),.008,'iron')
    box(x,-1.13,.01,3.35,3.01,.02,'plum','Rugs')
    stand(x-1.14,-1.26)
    desk(x,-3.34,-1,2.54,.72)
    for s in (-1,1):
        u=x+s*.91
        box(u,-3.34,.995,.29,.268,.46,'black')
        for z,r in [(.94,.101),(1.12,.046)]:
            tube((u,-3.21,z),(u,-3.188,z),r,'grey',n=24)
    box(x,-3.35,1.13,.89,.068,.50,'black')
    box(x,-3.31,1.13,.82,.018,.43,'blue')
    box(x,-3.36,.828,.065,.073,.218,'iron')
    for k in range(20):
        box(x+(k-9.5)*.036,-3.297,1.13,.017,.01,.04+.24*abs(sin(k*1.73)),'mint','Details')

for i,(a,b) in enumerate([(-.40,6.92),(6.92,14.24),(18.08,25.4),(25.4,32.72)]):
    code=f'V10{i+1}'
    room=code+' Vocal booth'
    x=(a+b)/2
    entry(a,b,3.7,x,1.02,'plum',code,-1)
    wall(a,-4.2,b,-4.2)
    if i!=3: wall(b,-4.2,b,3.7)
    if i==2: wall(a,-4.2,a,3.7)
    lights(x,-.2,2,2,3.42,3.9)
    vocal(x,-4.04)
    for s in (-1,1):
        for j in range(5):
            box(x+s*3.47,-3.11+j*1.41,1.43,.155,1.11,2.17,'plum' if j%2 else 'ridge','Absorbers')

room='03 Music passage'
lights(16.16,-.24,1,2,3,3.6)
room='M101 Ensemble hall'
entry(14.24,18.08,-4.2,16.16,1.68,'blue','M101',-1)
lights(16.16,-10.5,8,3,4,3.9)
for x in (7.8,24.5):
    for j in range(3):
        for k in range(6):
            u=x+(k-2.5)*1.89
            v=-7.33-j*2.17
            chair(u,v,-1,'blue')
            stand(u,v-.78)
box(16.16,-14.94,.135,16,3.12,.27,'oak','Stage')
for k in range(13):
    box(16.16+(k-6)*1.12,-16.33,1.52,1.09,.125,2.46,'blue' if k%2 else 'teal','Backdrop')
for x in (9.22,23.1):
    box(x,-14.86,.98,.72,.61,1.42,'black')
    for z in (.75,1.31): tube((x,-14.56,z),(x,-14.52,z),.226,'grey',n=28)

for (name,part),(verts,faces,colors) in groups.items():
    mesh=bpy.data.meshes.new(name+' / '+part)
    mesh.from_pydata(verts,[],faces)
    material_ids={c:i for i,c in enumerate(dict.fromkeys(colors))}
    for c in material_ids: mesh.materials.append(mats[c])
    mesh.polygons.foreach_set('material_index',[material_ids[c] for c in colors])
    mesh.update()
    obj=bpy.data.objects.new(mesh.name,mesh)
    put(obj,name)

# Export the actual triangle data used by Blender. Keep only the flight
# storey, including the west entrance threshold, and exclude open scenery.
def floor_mesh():
    with (tmp/'floor.bin').open('wb') as stream:
        count=0
        for ob in scene.objects:
            if ob.type!='MESH' or ob.name in ('zhiyi_ground','zhiyi_foliage'): continue
            mesh=ob.data
            mesh.calc_loop_triangles()
            vs=[tuple(ob.matrix_world @ v.co) for v in mesh.vertices]
            for t in mesh.loop_triangles:
                poly=[vs[i] for i in t.vertices]
                if ob.name.startswith('zhiyi_'):
                    if min(p[2] for p in poly)>H or max(p[2] for p in poly)<-.03: continue
                    for axis,limit,sign in [(0,-37.78,1),(0,33.69,-1),(1,-17.69,1),(1,22.57,-1),(2,-.03,1),(2,H,-1)]:
                        if not poly: break
                        poly,_=split(poly,axis,limit,sign)
                elif min(p[2] for p in poly)>H+.0001: continue
                for i in range(2,len(poly)):
                    stream.write(struct.pack('<9f',*poly[0],*poly[i-1],*poly[i]))
                    count+=1
        print('Sample triangles',count,flush=True)

scene.world=bpy.data.worlds.new('Daylight')
scene.world.use_nodes=True
scene.world.node_tree.nodes.get('Background').inputs[0].default_value=(.77,.87,1,1)
scene.world.node_tree.nodes.get('Background').inputs[1].default_value=.74
sun=bpy.data.lights.new('Afternoon','SUN')
sun.energy=2.7
sun.angle=.075
ob=bpy.data.objects.new('Afternoon',sun)
ob.rotation_euler=(.83,-.56,-.25)
put(ob,'90 Views')
scene.render.engine='CYCLES'
scene.cycles.samples=12
scene.cycles.max_bounces=4
scene.cycles.use_denoising=True
scene.render.resolution_x=1280
scene.render.resolution_y=800
scene.render.resolution_percentage=100
scene.view_settings.exposure=1.1
scene.render.image_settings.file_format='PNG'
views={
    'corridor':((-10,5.15,1.49),(4.5,5.72,1.45),19),
    'classroom':((-35.79,8.04,1.86),(-30.49,16.61,1.01),20),
    'piano':((1.31,11.96,1.62),(4.08,16.61,1.02),25),
    'vocal':((5.71,1.70,1.67),(3.04,-2.13,1.23),22),
    'ensemble':((13.12,-5.26,1.89),(18.25,-14.15,1.05),20),
    'lobby':((-16,-9.22,1.54),(-15,4.65,1.42),20)}
for name,(a,b,lens) in views.items():
    cam=bpy.data.cameras.new(name)
    cam.lens=lens
    ob=bpy.data.objects.new(name,cam)
    ob.location=a
    ob.rotation_euler=(Vector(b)-Vector(a)).to_track_quat('-Z','Y').to_euler()
    put(ob,'90 Views')
cam=bpy.data.cameras.new('plan')
cam.type='ORTHO'
cam.ortho_scale=76
cam.clip_start=47.93
ob=bpy.data.objects.new('plan',cam)
ob.location=(-2,2.5,50)
put(ob,'90 Views')
scene.camera=bpy.data.objects['corridor']
bpy.context.view_layer.update()
floor_mesh()
(out/'zhiyi_indoor_doors.json').write_text(json.dumps(doors,indent=2))
bpy.ops.object.select_all(action='DESELECT')
for area in bpy.context.screen.areas:
    if area.type=='VIEW_3D':
        area.spaces.active.region_3d.view_perspective='CAMERA'
        area.spaces.active.overlay.show_overlays=False
        area.spaces.active.shading.color_type='MATERIAL'
        area.spaces.active.shading.show_cavity=True
bpy.context.preferences.filepaths.save_version=0
bpy.ops.file.pack_all()
bpy.ops.wm.save_as_mainfile(filepath=str(out/'zhiyi_indoor.blend'),compress=True)
