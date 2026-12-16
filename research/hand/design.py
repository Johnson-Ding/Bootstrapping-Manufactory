"""BH03 modular hand. Run with cadquery 2.8 in this directory. Millimetres."""
import cadquery as cq, math, json, itertools
from pathlib import Path
W=cq.Workplane
out=Path("mesh");out.mkdir(exist_ok=True)
colors={'ivory':'e9e7da','slate':'263741','al':'9eacaf','orange':'f37432','pad':'18282d','mint':'60ddbe','brass':'ebba58'}
parts=[];sites=[(-28,36,0),(28,36,0),(0,-36,180)]
def box(x,y,z,a,b,c,r=0):
 s=W('XY').box(a,b,c)
 if r:s=s.edges().fillet(r)
 return s.translate((x,y,z))
def cyl(x,y,z,r,h):return W('XY').circle(r).extrude(h).translate((x,y,z))
def plate(x,y,z,a,b,h,r):
 return W('XY').box(a,b,h).edges('|Z').fillet(r).translate((x,y,z))
def add(k,name,obj,col):
 if k:
  x,y,a=sites[k-1];obj=obj.rotate((0,0,0),(0,0,1),a).translate((x,y,0))
 assert obj.val().isValid(),name
 parts.append((k,str(k)+'_'+name,obj,col))
# Deck at z=0. Three front-entry tapered sockets and blind bores.
palm=plate(0,0,-9,114,144,18,19).edges('not |Z').fillet(2)
# Bearing and drive envelopes, rotor top flush with deck
palm=palm.cut(cyl(0,-36,-16,31.5,18))
rotor=cyl(0,-36,-13,31,13)
add(0,'bearing',cyl(0,-36,-16,30,3),'slate')
holes=[(-19.5,-14),(19.5,14)]
for k,(x,y,a) in enumerate(sites,1):
 cut=W('XY').workplane(offset=-6).rect(30.8,28.8).workplane(offset=3).rect(30.8,28.8).workplane(offset=3.1).rect(37,35).loft(ruled=True)
 obj=palm if k!=3 else rotor
 obj=obj.cut(cut.translate((x,y,0)))
 for u,v in holes:
  m=1 if a==0 else -1
  obj=obj.cut(cyl(x+m*u,y+m*v,-12,1.6,13))
 if k==3:rotor=obj
 else:palm=obj
 for i in range(5):add(0,f'contact{k}_{i}',cyl(x+4*(i-2),y,-6,1.25,.85),'brass')
add(0,'turntable',rotor,'slate')
add(0,'bezel',cyl(0,-36,0,30.9,1).cut(cyl(0,-36,-1,29.6,3)),'orange')
add(0,'index',box(0,-63,.45,3,4,.9,.35),'mint')
# Palm camera cartridge: 16x12 board and 10 mm lens envelope.
pocket=plate(0,5,-3,16.6,12.6,14,1)
palm=palm.cut(pocket).cut(box(0,5,-14,6,2,10))
add(0,'palm',palm,'ivory')
add(0,'camera_board',plate(0,5,-9.2,16,12,1.6,1),'mint')
add(0,'camera_body',plate(0,5,-5.2,12,11,6.4,1),'slate')
add(0,'camera_barrel',cyl(0,5,-2,5,6.8).cut(cyl(0,5,3.9,4,2)),'al')
add(0,'camera_glass',cyl(0,5,3.9,3.98,.85),'pad')

add(0,'gasket',plate(0,0,-19,110,140,2,18),'orange')
add(0,'back',plate(0,0,-26,110,140,12,18).edges('<Z').fillet(4),'slate')
for j,(z,r,h,col) in enumerate([(-38,36,6,'al'),(-41,35,3,'orange'),(-51,31,10,'slate')]):
 add(0,'wrist'+str(j),cyl(0,0,z,r,h).edges().fillet(.6),col)
add(0,'palm_pad',box(0,5,1.5,78,14,3,1.4).cut(cyl(0,5,-1,5.4,6)),'slate')
for i in [0,4]:add(0,'stripe'+str(i),box(i*6-12,5,3.3,2,10,.6,.28),'mint')
def drum(y,z,r,length,x=0):
 return W('YZ').circle(r).extrude(length).translate((x-length/2,y,z))
def tilt(obj,y,z,deg):return obj.rotate((0,0,0),(1,0,0),deg).translate((0,y,z))
for k in (1,2,3):
 base=plate(0,0,2.5,48,40,5,5).union(plate(0,0,-2.5,30,28,5,2).edges('<Z').chamfer(1))
 for j,(x,y) in enumerate(holes):
  base=base.cut(cyl(x,y,-1,1.8,8))
  screw=cyl(x,y,-10.8,1.5,15.8).union(cyl(x,y,5,2.8,3).edges('>Z').fillet(.35)).cut(W('XY').polygon(6,2.9).extrude(2).translate((x,y,6.4)))
  add(k,'bolt'+str(j),screw,'al')
 add(k,'shoe',base,'orange')
 root=box(0,0,21,26,34,32,3)
 add(k,'drive',root,'slate')
 for i in (-1,1):
  add(k,'grip'+str(i),box(0,i*17.8,20,22,1.6,18,.7),'mint')
 # One rigid link with a fixed bend. One flexion axis.
 z=43
 add(k,'axis',drum(0,z,10,28).cut(root),'slate')
 for side in [-1,1]:
  add(k,f'ring{side}',drum(0,z,8,1.6,14.8*side),'orange')
  add(k,f'hub{side}',drum(0,z,6,1,16.1*side),'al')
  add(k,f'cap{side}',drum(0,z,2.3,.6,16.9*side),'slate')
 bend=18
 link=box(0,0,z+23,25,18,40,3.2).union(tilt(box(0,0,17,25,18,42,4),0,z+40,bend)).cut(drum(0,z,10.15,32))
 # Neck bridges the radial clearance at the axle via the stationary hub envelope.
 add(k,'link',link,'ivory')
 add(k,'neck',drum(0,z,10.15,18).cut(drum(0,z,10,20)).intersect(box(0,0,z+9,20,15,8)),'al')
 add(k,'tactile',tilt(box(0,-11,21,23,4,29,1.9),0,z+40,bend),'pad')
 for i in range(-3,4):
  add(k,f'rib{i}',tilt(box(0,-13.4,21+i*3.4,16,.8,1.6,.38),0,z+40,bend),'slate')
asm=cq.Assembly(name='BH03')
manifest=[]
for k,name,o,col in parts:
 rgb=[int(colors[col][i:i+2],16)/255 for i in (0,2,4)]
 asm.add(o,name=name,color=cq.Color(*rgb))
 o.val().exportStl(str(out/(name+'.stl')),tolerance=.045,angularTolerance=.16)
 manifest.append([k,name,col,colors[col]])
asm.export('BH03.step')
Path('parts.json').write_text(json.dumps(manifest))
for k in [0,1]:
 grp=cq.Compound.makeCompound([o.val() for j,_,o,_ in parts if j==k])
 cq.exporters.export(grp,['palm.step','finger.step'][k])

print('parts',len(parts))
items=[(n,o.val(),o.val().BoundingBox()) for k,n,o,c in parts]
bad=[]
for (a,u,p),(b,v,q) in itertools.combinations(items,2):
 if any(getattr(p,c+'max')<=getattr(q,c+'min')+1e-6 or getattr(q,c+'max')<=getattr(p,c+'min')+1e-6 for c in 'xyz'):continue
 vol=u.intersect(v).Volume()
 if vol>1e-5:bad.append([a,b,vol])
print('static overlap',bad)
Path('static.json').write_text(json.dumps(bad))
