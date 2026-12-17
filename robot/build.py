"""Generate the mesh-free Bootstrap Hand / BH-03i inspection model."""
from pathlib import Path
from xml.etree import ElementTree as ET
add=ET.SubElement
root=ET.Element('mujoco',model='Bootstrap Hand / BH-03i')
add(root,'compiler',angle='radian')
add(root,'option',timestep='.001')
add(add(root,'visual'),'headlight',ambient='.38 .38 .38',diffuse='.65 .65 .65')
add(root,'asset')
add(root,'equality')
world=add(root,'worldbody')
add(world,'light',pos='1 -1 4',dir='0 0 -1')
add(world,'geom',name='floor',type='plane',size='6 6 .1',rgba='.24 .3 .35 1')
base=add(world,'body',name='base')
motors=add(root,'actuator')
sensors=add(root,'sensor')
ink='.045 .08 .115 1'
white='.78 .85 .86 1'
gold='.98 .42 .065 1'
teal='.06 .48 .52 1'
def part(b,pos,size,color,axis=None):
    attrs={}
    if axis:attrs['euler']=axis
    add(b,'geom',type='box' if len(size.split())==3 else 'cylinder',size=size,pos=pos,rgba=color,**attrs)
def joint(parent,name,pos,axis,bounds='-1.4 1.4'):
    body=add(parent,'body',name=name,pos=pos,gravcomp='1')
    add(body,'joint',name=name,type='hinge',axis=axis,range=bounds,damping='4')
    add(motors,'position',name=name,joint=name,kp='60',ctrlrange=bounds)
    return body
part(base,'0 0 .19','.22 .245 .108',ink)
part(base,'0 0 .315','.205 .23 .024',gold)
part(base,'0 0 .67','.105 .139 .33',white)
part(base,'.11 0 .7','.012 .094 .22',ink)
part(base,'0 0 1.06','.118 .25 .125',white)
part(base,'0 0 1.22','.063 .055',ink)
part(base,'.025 0 1.34','.10 .17 .074',ink)
part(base,'.132 0 1.35','.012 .132 .034',teal)
add(base,'camera',name='head',pos='.15 0 1.33',xyaxes='0 -1 0 .76 0 .65',fovy='72')
for side,direction in [('right',-1),('left',1)]:
    for x in [-.14,.14]:
        part(base,f'{x} {direction*.25} .111','.11 .042',ink,'1.5708 0 0')
        part(base,f'{x} {direction*.294} .111','.068 .008',white,'1.5708 0 0')
    shoulder=joint(base,side+'_shoulder',f'0 {direction*.315} 1.11','0 1 0')
    part(shoulder,'0 0 0','.082 .055',teal,'1.5708 0 0')
    part(shoulder,'.146 0 .047','.14 .043 .045',white,'0 -.31 0')
    elbow=joint(shoulder,side+'_elbow','.285 0 .092','0 1 0')
    part(elbow,'0 0 0','.067 .054',ink,'1.5708 0 0')
    part(elbow,'.117 0 -.064','.126 .04 .04',white,'0 .50 0')
    wrist=joint(elbow,side+'_wrist','.239 0 -.145','0 0 1')
    part(wrist,'0 0 0','.062 .052',gold)
    # Local -Z points out of the palm. Rotate the 114 x 144 mm footprint
    # so the two parallel fingers sit on the -X edge.
    palm=add(wrist,'body',name=side+'_palm',gravcomp='1',pos='0 0 -.064')
    part(palm,'0 0 0','.072 .057 .012',white)
    part(palm,'0 0 -.014','.067 .052 .002',ink)
    part(palm,'-.005 0 -.018','.009 .008 .002',teal)
    add(palm,'camera',name=side,pos='-.005 0 -.021',xyaxes='0 -1 0 1 0 0',fovy='104.822')
    yaw=joint(palm,side+'_thumb_yaw','.036 0 -.021','0 0 1','-.8 .8')
    part(yaw,'0 0 0','.029 .005',gold)
    for digit,y in [('f1',-.028),('f2',.028),('thumb',0)]:
        thumb=digit=='thumb'
        key=f'{side}_{digit}'
        finger=joint(yaw if thumb else palm,key+'_flex',
                     '0 0 -.019' if thumb else f'-.036 {y} -.040',
                     '0 1 0' if thumb else '0 -1 0','-.15 .55')
        part(finger,'0 0 0','.014 .014',teal,'1.5708 0 0')
        part(finger,'0 0 -.031','.011 .013 .030',white)
        part(finger,'0 0 -.074','.012 .013 .015',ink)
        # Limit each sensor volume to the inward face of its distal pad.
        x='-.012' if thumb else '.012'
        add(finger,'site',name=key,type='box',pos=f'{x} 0 -.074',
            size='.002 .014 .016',rgba='0 0 0 0')
        add(sensors,'touch',name=key,site=key)
add(add(root,'keyframe'),'key',name='home',ctrl=' '.join(['0']*len(motors)),qpos=' '.join(['0']*len(motors)))
ET.indent(root)
Path(__file__).with_name('scene.xml').write_bytes(ET.tostring(root))
