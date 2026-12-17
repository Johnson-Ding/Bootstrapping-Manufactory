from diagnostics import *
path=next((Path('../evidence')/sys.argv[1]).glob('06f-*.npz'))
data=np.load(path)
rows=data['rows']
meta=json.loads(str(data['summary']))
m=load()
d=mj.MjData(m)
begin=meta['end']-len(rows)
arr=[]
for j,row in enumerate(rows[-3500:]):
    d.qpos[:]=row[:m.nq]
    mj.mj_kinematics(m,d)
    a=d.body('product_rotor')
    b=d.body('BH_thumb')
    R=a.xmat.reshape(3,3).T
    x=R@(b.xpos-a.xpos)*1000+[0,36,0]
    r=np.degrees(logrot(R@b.xmat.reshape(3,3)))
    arr.append([meta['end']-3499+j,np.linalg.norm(x),np.linalg.norm(r),*x,*r])
a=np.array(arr)
print(a[np.argmin(a[:,1]+.5*a[:,2])].round(3),a[-1].round(3),((a[:,1]<=1)&(a[:,2]<=2)).sum())
mj.mj_forward(m,d)
for c in d.contact:
    if 'BH_thumb' in [m.body(m.geom_bodyid[i]).name for i in c.geom]:print(c.geom,(c.pos*1000).round(2),[(m.geom_pos[j]*1000).round(2).tolist() for j in c.geom],round(c.dist*1000,4))
