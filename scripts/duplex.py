"""Build both floors, stairs and exterior from the building OBJ in Blender 4.5."""
import bpy, bmesh, sys, struct, math, json
from pathlib import Path
from runpy import run_path
from collections import defaultdict
from math import cos,sin,pi
from mathutils import Vector

root=Path(__file__).resolve().parents[1]
out=root/'scenes'
tmp=Path(sys.argv[sys.argv.index('--')+1])
entries=run_path(str(root/'scripts'/'duplex_ground.py'))['doors']
scene=bpy.context.scene
F=3.744
C=7.044
# Stair centre X, lower approach edge Y, clear slab cut width.
stairs=[(-12.48,2.55,2.8),(31.10,-5.34,2.68)]
run=24*.31+1.56
def opening(x,y,w):
    return (x-w/2,x+w/2,y-run,y+.1,2.84,F+.01)
holes=[opening(*st) for st in stairs]
bridge=(-5.2,.18,-.51,3.09,F-.015,C+.02)
exit_cut=(32.58,33.78,-9.98,-2.82,F+.001,C+.05)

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

def planes(bounds):
    for j,value in enumerate(bounds):
        yield j//2,value,1 if j%2==0 else -1

def cut(ob,bounds,whole=False):
    """Subtract a box from the surface, retaining material slots and corner UVs."""
    bm=bmesh.new()
    bm.from_mesh(ob.data)
    uv=bm.loops.layers.uv.active
    remove=[]
    add=[]
    for f in bm.faces:
        if any(all((v.co[i]-v0)*s<0 for v in f.verts) for i,v0,s in planes(bounds)):continue
        poly=[(*l.vert.co,*l[uv].uv) if uv else tuple(l.vert.co) for l in f.loops]
        remove.append(f)
        if whole: continue
        for i,v0,s in planes(bounds):
            if not poly: break
            poly,frag=split(poly,i,v0,s)
            if len(frag)>=3:add.append((frag,f.material_index))
    if remove:
        bmesh.ops.delete(bm,geom=remove,context='FACES')
        vertices=[]
        for polygon,mid in add:
            verts=[bm.verts.new(p[:3]) for p in polygon]
            vertices.extend(verts)
            f=bm.faces.new(verts)
            f.material_index=mid
            if uv:
                for l,p in zip(f.loops,polygon):l[uv].uv=p[3:]
        if vertices:bmesh.ops.remove_doubles(bm,verts=vertices,dist=.00001)
        bm.to_mesh(ob.data)
        ob.data.update()
    bm.free()

for name in ('zhiyi_structure','zhiyi_glass'):
    obj=scene.objects[name]
    for bounds in [bridge,holes[1],exit_cut]:cut(obj,bounds)
for obj in list(scene.objects):
    if obj.name.endswith(' / Ceiling'):
        for bounds in holes:cut(obj,bounds)
    if obj.name.endswith(' / Lighting'):
        for bounds in holes:cut(obj,bounds,True)

# Blend the existing sloping apron down to meet the lowest outdoor riser.
# Keep all terrain and original paving attributes, including their separation.
ground=scene.objects['zhiyi_ground'].data
for v in ground.vertices:
    x,y,z=v.co
    a=max(0,min(1,(8.5-abs(x-38.56))/2.3,(6-abs(y+30.1))/3.25))
    if a:
        v.co.z=(1-a)*z+a*min(z,.015)
# Paved overlays are 6 cm above the grass.
for f in ground.polygons:
    m=ground.materials[f.material_index]
    if any(n.type=='TEX_IMAGE' and n.image and 'paving' in n.image.name for n in m.node_tree.nodes):
        for i in f.vertices:
            v=ground.vertices[i]
            if abs(v.co.z-.015)<.000001:v.co.z=.059
ground.update()
groups=defaultdict(lambda:[[],[],[]])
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

def slab(x0,x1,y0,y1,z,t,m='wall',part='Slabs'):
    box((x0+x1)/2,(y0+y1)/2,z-t/2,x1-x0,y1-y0,t,m,part)

def label(body,x,y,z,size,angle=0):
    c=bpy.data.curves.new(body,'FONT')
    c.body=body
    c.align_x='CENTER'
    c.align_y='CENTER'
    c.size=size
    c.extrude=.003
    c.materials.append(bpy.data.materials['ivory'])
    ob=bpy.data.objects.new(body,c)
    collection(room).objects.link(ob)
    ob.location=(x,y,z)
    ob.rotation_euler=(pi/2,0,angle)

def collection(name):
    if name not in bpy.data.collections:
        scene.collection.children.link(bpy.data.collections.new(name))
    return bpy.data.collections[name]

def rail(a,b,spacing=.58):
    a,b=Vector(a),Vector(b)
    n=math.ceil((b-a).length/spacing)
    for i in range(n+1):
        p=a.lerp(b,i/n)
        tube(p-Vector((0,0,.08)),p+Vector((0,0,1.04)),.025,'iron','Balusters')
    for z in (.32,.68,1.04):
        v=Vector((0,0,z))
        tube(a+v,b+v,.044 if z>1 else .016,'oak' if z>1 else 'iron','Handrails')

room='20 Upper deck'
a,b,c,d,_,_=holes[0]
for rect in [(-36.88,a,-10.46,21.66),(b,-4.59,-10.46,21.66),(a,b,-10.46,c),(a,b,d,21.66)]:
    slab(*rect,F,.746)
for rect in [(-36.88,-4.59,-10.46,21.66),(-.46,32.77,-16.78,18.06),bridge[:4]]:
    slab(*rect,C+.12,.12,'wall','Upper ceiling')
# The original east deck overlaps the facade. Only the connecting strip is new.
slab(-4.59,.18,-.51,3.09,F,.24,'grey')
for y in (-.46,3.04):
    box(-2.51,y,F+1.65,4.6,.1,3.30,'teal','Connector')
    box(-2.51,y+(.061 if y<0 else -.061),F+.94,4.6,.02,.10,'gold','Connector')
for x in (-4.91,-.08):
    box(x,1.29,F+3.04,.21,3.5,.52,'teal','Connector')
    for y in (-.30,2.88):box(x,y,F+1.39,.21,.22,2.78,'teal','Connector')
label('02   /   EAST',-5.023,1.29,F+3.03,.25,-pi/2)

for j,(x,y,w) in enumerate(stairs):
    room=['21 West stair','22 East stair'][j]
    h=F/24
    for i in range(24):
        front=y-.31*i-(1.56 if i>=12 else 0)
        top=(i+1)*h
        box(x,front-.155,(top-.078)/2,w,.31,top+.002,'teal','Risers')
        box(x,front-.155,top-.019,w,.31,.038,'maple','Treads')
        box(x,front-.012,top+.002,w,.023,.004,'gold','Nosing')
    edge=y-12*.31
    slab(x-w/2,x+w/2,edge-1.56,edge,F/2-.038,F/2-.038,'teal','Landing')
    slab(x-w/2,x+w/2,edge-1.56,edge,F/2+.002,.04,'maple','Landing')
    for s in [-1,1]:
        xx=x+s*(w/2-.08)
        for y0,z0,y1,z1 in [(y,h*.55,edge,F/2),(edge,F/2,edge-1.56,F/2),
                            (edge-1.56,F/2,y-run,F)]:
            rail((xx,y0,z0),(xx,y1,z1))
        xx=x+s*(w/2+.025)
        box(xx,y-run/2+.05,3.342,.05,run+.1,.804,'oak','Well liner')
        rail((xx,y+.1,F),(xx,y-run,F))
        for k in range(6):
            box(xx,y-.61-k*1.51,F+.048,.086,.6,.066,'light','Stair lights')
    rail((x-w/2,y+.1,F),(x+w/2,y+.1,F))
    box(x,y+.12,3.342,w,.05,.804,'teal','Well liner')
    label('02   /   STUDIO',x,y+.152,3.346,.218,pi)
    box(x,y-run-.025,3.342,w,.05,.804,'oak','Well liner')

# Upper teaching floor. Room extents are given in the original world axes.
def wall(x1,y1,x2,y2,m='wall'):
    box((x1+x2)/2,(y1+y2)/2,F+1.65,abs(x2-x1) or .16,abs(y2-y1) or .16,3.3,m,'Walls')

doors={}
def entry(x0,x1,y,x,code,s,m):
    half=.73
    wall(x0,y,x-half,y)
    wall(x+half,y,x1,y)
    box(x,y,F+2.865,1.46,.16,.87,'wall','Walls')
    for dx in (-.68,.68):box(x+dx,y,F+1.17,.1,.24,2.34,m,'Doors')
    box(x,y,F+2.385,1.46,.24,.09,m,'Doors')
    box(x,y-.1*s,F+2.77,1.24,.05,.44,m,'Doors')
    label(code,x,y-.13*s,F+2.77,.26,0 if s==1 else pi)
    doors[code]=[x,y,1.26,s]

def lights(xs,ys):
    for x in xs:
        for y in ys:
            box(x,y,C-.025,1.86,.24,.05,'light','Lighting')

def table(x,y,w,d,height):
    box(x,y,F+height-.036,w,d,.072,'maple','Tables')
    for i in [-1,1]:
        for j in [-1,1]:
            box(x+i*(w/2-.09),y+j*(d/2-.09),F+height/2-.03,.064,.064,height-.06,'iron','Tables')

def stool(x,y):
    tube((x,y,F+.46),(x,y,F+.52),.24,'oak','Stools',24)
    for k in range(3):
        a=k*2*pi/3
        tube((x+.21*cos(a),y+.21*sin(a),F),(x+.15*cos(a),y+.15*sin(a),F+.46),.024,'iron','Stools')

def easel(x,y,key):
    for s in [-1,1]:
        tube((x+s*.47,y-.38,F),(x+s*.16,y+.07,F+1.98),.042,'oak','Easels')
    tube((x,y+.58,F),(x,y,F+1.76),.047,'oak','Easels')
    box(x,y-.25,F+.75,1.13,.19,.07,'oak','Easels')
    box(x,y-.29,F+1.34,.98,.045,1.12,'ivory','Canvases')
    box(x-.09,y-.322,F+1.23,.56,.021,.67,key,'Canvases')
    tube((x+.14,y-.34,F+1.51),(x+.14,y-.369,F+1.51),.23,'gold','Canvases',32)
    stool(x,y-1.16)

room='A201 Life drawing'
entry(-36.8,-20.7,3.24,-23.2,'A201',1,'rust')
wall(-20.7,3.24,-20.7,21.6)
lights([-34,-30,-26,-22],[5.8,10,14,18.5])
for i in range(4):
    for k in range(4):
        easel(-34.7+3.47*i,7.63+3.14*k,['blue','rust','teal','plum'][(i+k)%4])
tube((-28.6,19.3,F),(-28.6,19.3,F+.29),1.48,'oak','Dais',48)
box(-28.6,19.3,F+.78,.75,.75,.98,'wall')
box(-28.6,19.3,F+1.69,.60,.60,.84,'rust',rot=.7)

room='A202 Print workshop'
entry(-20.7,-4.66,3.24,-7.44,'A202',1,'teal')
lights([-18,-14,-10,-6],[5.8,10,14,18.5])
for x in (-17.6,-12.9,-8.2):
    for y in (7.8,12,16.2):
        table(x,y,3.15,1.55,.87)
        for s in (-1,1):
            for d in (-1,1):stool(x+s*.84,y+d*1.14)
        for k,m in enumerate(('mint','rust','ivory')):
            box(x+.22*k,y+.06*k,F+.88+.018*k,1,.68,.017,m,rot=.19*k)
for x in (-18,-14,-10,-6.8):
    for k in range(5):box(x,20.86,F+.21+k*.49,2.84,.62,.072,'oak','Racks')
    for dx in (-1.39,1.39):box(x+dx,20.86,F+1.16,.056,.62,2.32,'iron','Racks')
    for k in range(10):
        tube((x-1.13+.249*k,20.52,F+.39),(x-1.13+.249*k,21.08,F+.39),.112,'ivory','Racks')

room='G201 Exhibition'
lights([-34,-30,-26,-22,-18,-14,-10,-6],[-8,-4,.94])
for j,x in enumerate((-33.3,-27.9,-22.5,-17.5)):
    y=-3.42-2.25*(j%2)
    box(x,y,F+1.32,3.26,.22,2.64,'wall','Screens')
    for s,m in [(-1,'rust'),(1,'teal')]:
        box(x,y+.13*s,F+1.39,2.62,.06,1.86,'iron','Artwork')
        box(x,y+.17*s,F+1.39,2.5,.04,1.74,'ivory','Artwork')
        box(x-.41,y+.21*s,F+1.28,1.1,.055,1.22,m,'Artwork')
        tube((x+.29,y+.25*s,F+1.55),(x+.29,y+.28*s,F+1.55),.59,'gold','Artwork',48)

room='D201 Dance studio'
entry(-.38,6.4,4.93,3.62,'D201',1,'blue')
entry(24,32.72,4.93,27.8,'D202',1,'blue')
wall(16.16,5.22,16.16,18)
lights([2,6,10,14,18,22,26,30],[1.4,7.2,11.4,15.68])
for x in (7.93,24.1):
    slab(x-7.68,x+7.68,5.44,17.71,F+.025,.025,'maple','Parquet')
    for i in range(8):
        box(x-6.65+i*1.9,17.46,F+1.55,1.89,.08,2.87,'mint','Barre wall')
    for h in (.9,1.19):
        tube((x-7.3,16.92,F+h),(x+7.3,16.92,F+h),.047,'oak','Barres')
    for k in range(7):
        box(x-7.1+k*2.37,16.92,F+.613,.052,.052,1.19,'iron','Barres')
    for k in range(4):
        slab(x-5.52+k*3.16,x-4.52+k*3.16,9.23,11.52,F+.045,.02,'teal','Mats')

room='S201 Sculpture'
entry(-.4,23.34,-.78,20.28,'S201',-1,'rust')
wall(23.34,-.78,23.34,-16.74)
lights([2,6,10,14,18,22,26,30],[-3.4,-8,-12.5,-15.5])
for i,x in enumerate((2.2,7.6,13,18.4)):
    for j,y in enumerate((-4.5,-9,-13.5)):
        if i==3 and j==0:continue
        table(x,y,2.49,1.58,.84)
        stool(x-.4,y+1.2)
        for k in range(4):
            box(x+.16*sin(k+i),y,F+1.01+.34*k,.89-.11*k,.89-.09*k,.34,
                ['rust','teal','ivory'][(i+j)%3],'Sculptures',rot=.28*k+.25*j)

room='23 East terrace'
# Frame the existing east arcade. Preserve the deck, original outside staircase
# and guard glazing. Add a central handrail pair to the wide outdoor stairs.
for y in (-10.03,-2.77):
    box(33.2,y,F+1.51,.98,.21,3.02,'iron','Exit')
box(33.2,-6.4,F+3.15,1.02,7.47,.30,'teal','Exit')
label('TERRACE    /    02',32.68,-6.4,F+3.15,.206,-pi/2)
for x in (35.02,42.0):
    rail((x,-21.41,F),(x,-30.08,.125))
    rail((x,-17.36,F),(x,-21.41,F))
for k in range(3):
    box(42.36,-5.66-5.15*k,F+.48,.6,3.45,.13,'oak','Bench')
    for dy in (-1.39,1.39): box(42.36,-5.66-5.15*k+dy,F+.21,.52,.12,.42,'iron','Bench')
# Warm light over the inter-wing link.
lights([-2.5],[1.27])

for (name,part),(verts,faces,colors) in groups.items():
    mesh=bpy.data.meshes.new(name+' / '+part)
    mesh.from_pydata(verts,[],faces)
    ids={c:i for i,c in enumerate(dict.fromkeys(colors))}
    for c in ids:
        if c not in bpy.data.materials:raise ValueError(c)
        mesh.materials.append(bpy.data.materials[c])
    mesh.polygons.foreach_set('material_index',[ids[c] for c in colors])
    mesh.update()
    collection(name).objects.link(bpy.data.objects.new(mesh.name,mesh))

views={
 'west_stair':((-13.05,6.19,1.50),(-12.25,-2.42,2.51),20),
 'landing':((-16.8,-8.95,5.38),(-10.42,-1.84,4.21),18),
 'east_stair':((28.55,-15.65,5.46),(31.06,-8.85,3.18),19),
 'gallery':((-35.45,.39,5.36),(-21,-2.46,5.16),20),
 'drawing':((-22.21,4.37,5.58),(-29.8,14.56,4.82),21),
 'print':((-6.12,5.25,5.38),(-14.5,14.05,4.76),21),
 'dance':((1.2,6.04,5.34),(8.35,13.95,4.83),18),
 'sculpture':((21.52,-2.12,5.53),(11.54,-9.83,4.89),22),
 'exit':((26.51,-5.28,5.23),(36.7,-6.77,5.19),21),
 'terrace':((40.88,-18.29,5.61),(34,-6.77,5.44),19),
 'outside':((40.55,-35.22,2.24),(36.41,-17.52,5.53),22)}
for name,(a,b,lens) in views.items():
    cam=bpy.data.cameras.new(name)
    cam.lens=lens
    ob=bpy.data.objects.new(name,cam)
    ob.location=a
    ob.rotation_euler=(Vector(b)-Vector(a)).to_track_quat('-Z','Y').to_euler()
    collection('90 Views').objects.link(ob)
for name,height in [('lower',2.04),('upper',F+2.04)]:
    cam=bpy.data.cameras.new(name)
    cam.type='ORTHO'
    cam.ortho_scale=92
    cam.clip_start=50-height
    ob=bpy.data.objects.new(name,cam)
    ob.location=(3,-4.5,50)
    collection('90 Views').objects.link(ob)
scene.camera=scene.objects['west_stair']
bpy.context.view_layer.update()

# Crop the original shell and terrain only for the simulation map. Keep a
# continuous apron from the west entry to the foot of the outdoor stairs.
bounds=(-38.5,46,-37,23,-2,C+.002)
with (tmp/'duplex.bin').open('wb') as stream:
    count=0
    # Sample the upper face of each tread before hidden layers in the
    # same 5 cm cell, including the original exterior step boxes.
    def priority(ob):
        return 0 if ob.name.endswith((' / Treads',' / Landing',' / Slabs')) else 1
    for ob in sorted(scene.objects,key=priority):
        if ob.type!='MESH' or ob.name=='zhiyi_foliage':continue
        me=ob.data
        me.calc_loop_triangles()
        vs=[tuple(ob.matrix_world@v.co) for v in me.vertices]
        for t in sorted(me.loop_triangles,key=lambda t: t.normal.z < .999):
            poly=[vs[k] for k in t.vertices]
            if min(p[2] for p in poly)>bounds[-1]:continue
            for i,limit,s in planes(bounds):
                if not poly:break
                if any((p[i]-limit)*s<0 for p in poly):
                    poly,_=split(poly,i,limit,s)
            for j in range(2,len(poly)):
                stream.write(struct.pack('<9f',*poly[0],*poly[j-1],*poly[j]))
                count+=1
print('DUAL triangles',count,flush=True)
entries.update(doors)
(out/'zhiyi_duplex_doors.json').write_text(json.dumps(entries,indent=2))
bpy.ops.file.pack_all()
bpy.context.preferences.filepaths.save_version=0
bpy.ops.wm.save_as_mainfile(filepath=str(out/'zhiyi_duplex.blend'),compress=True)
