import json, tempfile, os, subprocess, base64
from pathlib import Path
import numpy as np
import mujoco as mj

def render(review):
    renderer=Path(os.getenv("FACTORY_STILL",Path(__file__).with_name("preview_still.py")))
    if not renderer.is_file():raise ValueError("Configure the local Blender still renderer with FACTORY_STILL")
    m=mj.MjModel.from_xml_path(str(review/"scene.xml"))
    d=mj.MjData(m)
    mj.mj_resetDataKeyframe(m,d,m.key("home").id);mj.mj_forward(m,d)
    with tempfile.TemporaryDirectory() as tmp:
        p=Path(tmp)
        camera=d.camera("station")
        (p/'camera.json').write_text(json.dumps(dict(rot=camera.xmat.tolist(),pos=camera.xpos.tolist(),fovy=float(m.camera("station").fovy[0]))))
        parts=[]
        for i in range(m.ngeom):
            kind=int(m.geom_type[i])
            if m.geom_group[i]==3 or kind not in (5,6,7):continue
            material=m.geom_matid[i]
            color=m.mat_rgba[material] if material>=0 else m.geom_rgba[i]
            if color[3]<.1:continue
            if kind==7:
                k=m.geom_dataid[i]
                v=m.mesh_vertadr[k];f=m.mesh_faceadr[k]
                np.savez(p/f"{len(parts)}.npz",v=m.mesh_vert[v:v+m.mesh_vertnum[k]],f=m.mesh_face[f:f+m.mesh_facenum[k]])
            parts.append([kind,d.geom_xpos[i].tolist(),d.geom_xmat[i].tolist(),m.geom_size[i].tolist(),color[:3].tolist(),m.body(m.geom_bodyid[i]).name])
        (p/'objects.json').write_text(json.dumps(parts))
        subprocess.run([os.getenv("BLENDER","blender"),"-b","--factory-startup","--python-exit-code","1","-P",str(renderer),"--",tmp],stdin=subprocess.DEVNULL,stdout=subprocess.DEVNULL,timeout=300,check=True)
        (review.parent.parent/(review.name+"-blender-v1.png")).write_bytes((p/"studio.png").read_bytes())

def viewer(review,state,mode="both"):
    from html import escape
    p=review.parent.parent
    # view-02 is the native MuJoCo station capture from the signed-off input snapshot.
    native=review/"view-02.png"
    if mode=="mujoco":return str(native)
    studio=p/(review.name+"-blender-v1.png")
    if not studio.is_file():render(review)
    if mode=="blender":return str(studio)
    images=[studio,native]
    page=Path(__file__).with_name("viewer.html").read_text()
    for k,f in zip(("STUDIO","NATIVE"),images):
        page=page.replace("@"+k,base64.b64encode(f.read_bytes()).decode())
    info=json.loads((review/"spec.json").read_text())
    audit=json.loads((review/"audit.json").read_text())
    text=" · ".join(info["assumptions"]+audit["errors"])
    path=p/(review.name+".html")
    import xml.etree.ElementTree as ET
    xml=ET.parse(review/"scene.xml")
    rows=[]
    for obj in info["objects"]:
        g=xml.find(f".//body[@name='{obj['body']}']/geom")
        size=" × ".join(f"{2*float(t):g}" for t in g.get('size').split())
        rows.append(f"<li>{escape(obj['label'])}<b>{size} m</b></li>")
    path.write_text(page.replace("@REV",review.name).replace("@STATE",{"pending":"待确认","approved":"已确认","blocked":"碰撞检查未通过","changes_requested":"待修改"}.get(state,state)).replace("@INFO",escape(text)).replace("@ROWS","".join(rows)))
    return str(path)
