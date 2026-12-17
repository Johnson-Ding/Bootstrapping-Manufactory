"""Offline posture and movement only, no receipts inferred."""
from chain import *
from goal_harness import logrot
from score_no_pin import pose,SITES
def status(label):
 m=load()
 d=mj.MjData(m)
 rows=np.load(source(label))['rows']
 d.qpos[:]=rows[-1,:m.nq]
 mj.mj_forward(m,d)
 for n in ['BH_palm','product_rotor','BH_thumb','BH_f1','product_f1','BH_f2','gear_motor','product_f2','printed_link','sense_pad','power_driver','test30']:
    b=d.body(n)
    print(n,(1000*b.xpos).round(2),np.degrees(logrot(b.xmat.reshape(3,3))).round(2))
 for n,(p,off) in SITES.items():
    e=[]
    for row in rows[-2001::10]:
        d.qpos[:]=row[:m.nq];mj.mj_kinematics(m,d)
        x,R=pose(d,p,n)
        e.append([np.linalg.norm(1000*x-off),np.degrees(np.linalg.norm(logrot(R)))])
    print(n,'end',np.array(e[-1]).round(4),'max_last_2s',np.max(e,axis=0).round(4))
 for i in (2,3,4,5):print(i, d.joint('turn_'+str(i)).qpos[0],d.joint('feed_'+str(i)).qpos[0]*1e3)
if __name__=='__main__':status(sys.argv[1])
