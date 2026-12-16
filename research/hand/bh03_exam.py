"""Environment side only. No targets, poses or privileged forces sent to actor."""
import numpy as np
import mujoco as mj
from collections import defaultdict
from math import pi
SITES={'BH_f1':('BH_palm',[-28,36,0]),'BH_f2':('BH_palm',[28,36,0]),'BH_thumb':('product_rotor',[0,-36,0])}
HANDS={s:{s+'_'+f for f in ('f1','f2','thumb')} for s in ('left','right')}
def R(b):return b.xmat.reshape(3,3)
def pose(d,p,b):
 a,c=d.body(p),d.body(b)
 return R(a).T@(c.xpos-a.xpos),R(a).T@R(c)
def fits(d,p,b,offset,tol=1.5,degrees=3,rot=np.eye(3)):
 x,Q=pose(d,p,b)
 return np.linalg.norm(x*1000-offset)<=tol and np.trace(rot.T@Q)>=1+2*np.cos(np.radians(degrees))
def eligible(tool_grip,other_support,axial,bit_contact,spin,seat,power):
 return tool_grip and other_support and axial>=.15 and bit_contact and spin>0 and seat and power>0
def qualified(turn,feed,credited,seconds):
 return turn>=7.9*pi and .00195<=feed<=.00206 and credited>=7.5*pi and seconds>=1.5
class Exam:
 def __init__(self,m,record):
  self.m=m;self.record=record
  self.original=m.eq_data.copy();self.expected=self.original.copy()
  self.active=m.eq_active0.copy()
  self.done=set();self.used={};self.bolts={};self.timer=defaultdict(float)
  self.prev=np.zeros(6);self.credit=np.zeros(6);self.seconds=np.zeros(6)
  self.names=[m.body(i).name for i in m.geom_bodyid]
  self.pad_N=0.;self.travel=0.;self.last=None;self.minq=0
 def verify(self,d):
  if not np.array_equal(self.expected,self.m.eq_data) or not np.array_equal(self.active,d.eq_active):
   raise RuntimeError('constraint changed')
 def emit(self,d,k,**kw):
  if k in self.done:return
  self.done.add(k);self.record(dict(time=d.time,joint='fasten_'+k,**kw))
 def lock(self,d,k):
  i=self.m.equality('fasten_'+k).id
  p,b=[self.m.body(int(j)).name for j in (self.m.eq_obj1id[i],self.m.eq_obj2id[i])]
  x,Q=pose(d,p,b);q=np.empty(4);mj.mju_mat2Quat(q,Q.ravel())
  self.m.eq_data[i,3:10]=self.expected[i,3:10]=np.r_[x,q]
  self.active[i]=d.eq_active[i]=True
  self.emit(d,k,relative_pose=np.r_[x,q].tolist())
 def sustained(self,k,ok,dt):
  self.timer[k]=self.timer[k]+self.m.opt.timestep if ok else 0
  return self.timer[k]>=dt
 def update(self,d):
  if not d.time:return
  m=self.m;dt=m.opt.timestep
  force=defaultdict(float);normal=defaultdict(float);buf=np.empty(6)
  for i,c in enumerate(d.contact):
   g,h=c.geom;a,b=self.names[g],self.names[h]
   if not a and not b:continue
   mj.mj_contactForce(m,d,i,buf)
   force[a,b]+=buf[0];force[b,a]+=buf[0]
   if 'spindle' in (a,b) and m.geom('flat_bit').id in (g,h):
    other=b if a=='spindle' else a
    normal[other]+=max(0,(1 if a=='spindle' else -1)*buf[0]*np.dot(c.frame[:3],-R(d.body(other))[:,2]))
   if m.geom('blade').id in (g,h) and 'printed_link' in (a,b):force['blade','link']+=buf[0]
  self.pad_N=float(sum(val for (a,b),val in force.items() if a=='sense_pad' and b!='printed_link'))
  def support(side,*parts):
   return sum(force[f,p] for f in HANDS[side] for p in parts)>.25
  def grasp(side,obj):
   return force[side+'_thumb',obj]>.1 and sum(force[side+'_'+f,obj] for f in ('f1','f2'))>.1
  done=self.done
  door=d.joint('hinge').qpos[0]
  if door>1.1 and 'opened' not in done and any(support(s,'gate') for s in HANDS):self.emit(d,'opened')
  pos=d.body('printed_link').xpos.copy()
  if self.last is not None and 'opened' in done and force['blade','link']>.01 and any(grasp(s,'scraper') for s in HANDS):
   self.travel+=self.last[0]-pos[0]
   if self.travel>=.015:self.emit(d,'scraped',advance_m=float(self.travel))
  self.last=pos
  if 'scraped' in done and pos[0]<.65 and any(support(s,'printed_link') or grasp(s,'scraper') and force['scraper','printed_link']>.01 for s in HANDS):self.emit(d,'removed')
  if 'removed' in done and door<.06 and any(support(s,'gate') for s in HANDS):self.emit(d,'closed')
  if 'drive' not in done and self.sustained('drive',fits(d,'BH_f2','gear_motor',[0,0,0]) and force['gear_motor','BH_f2']>.1 and any(support(s,'gear_motor') for s in HANDS),.06):self.lock(d,'drive')
  if {'drive','closed'}<=done and 'pin' not in done:
   ok=fits(d,'product_f2','printed_link',[0,0,0],.8,2) and fits(d,'product_f2','cross_pin',[0,0,43],.75,3)
   if self.sustained('pin',ok and any(support(s,'cross_pin') for s in HANDS),.025):
    self.lock(d,'pin');self.lock(d,'link')
  if 'link' in done and 'pad' not in done:
   a=np.radians(108);c,h=np.cos(a),np.sin(a)
   ok=fits(d,'printed_link','sense_pad',[0,-17.3314,99.4494],1.2,4,np.array([[1,0,0],[0,c,-h],[0,h,c]]))
   if self.sustained('pad',ok and force['sense_pad','printed_link']>.1 and any(support(s,'sense_pad') for s in HANDS),.04):self.lock(d,'pad')
  if 'pad' in done:
   q=d.joint('product_f2_flex').qpos[0]
   if q>.12 and d.ctrl[m.actuator('product_f2_flex').id]>.12:self.emit(d,'bent')
   if self.pad_N>.25 and any(support(s,'sense_pad') for s in HANDS):self.emit(d,'touch_test')
   if {'bent','touch_test'}<=done and abs(q)<.03:self.emit(d,'module_test')
  for j in range(6):
   n='BH_M3_'+str(j);head='screw_'+str(j)
   turn=d.joint('turn_'+str(j)).qpos[0];delta=turn-self.prev[j];self.prev[j]=turn
   if j not in self.bolts:
    if turn>.1:continue
    for f,(p,off) in SITES.items():
     if f=='BH_f2' and 'module_test' not in done:continue
     if not fits(d,p,f,off,1,2) or force[p,f]<.01:continue
     x,Q=pose(d,f,n)
     for u in (-1,1):
      if (f,u) in self.used:continue
      ok=np.linalg.norm(1000*x-[19.5*u,14*u,0])<.35 and Q[2,2]>.999 and force[n,f]>.003
      if self.sustained((j,f,u),ok,.05):
       self.bolts[j]=(f,u);self.used[f,u]=j;self.lock(d,n+'_'+f)
    continue
   f,u=self.bolts[j];p,off=SITES[f]
   tip=pose(d,head,'spindle')[0]+pose(d,head,'spindle')[1]@[0,0,-.136]
   engaged=np.linalg.norm(tip[:2])<.001 and .0008<tip[2]<.0022 and R(d.body(head))[:,2]@R(d.body('spindle'))[:,2]>.996
   held=any(grasp(a,'power_driver') and support(b,f,p,'BH_palm','gear_motor' if f=='BH_f2' else f) for a,b in [('left','right'),('right','left')])
   seat=fits(d,p,f,off,1.2,2.5) and force[p,f]>.005
   ok=eligible(held,held,normal[head],engaged,d.joint('spin').qvel[0],seat,d.ctrl[m.actuator('power').id])
   if ok and delta>0:
    self.credit[j]+=min(delta,dt*15);self.seconds[j]+=dt
   elif delta<0:self.credit[j]=max(0,self.credit[j]+delta)
   feed=d.joint('feed_'+str(j)).qpos[0]
   if seat and qualified(turn,feed,self.credit[j],self.seconds[j]):
    self.emit(d,'tight_'+str(j),turn_rad=float(turn),feed_mm=float(feed*1000),paired_s=float(self.seconds[j]))
  for f,(p,off) in SITES.items():
   if f in done:continue
   ids=[self.used.get((f,u)) for u in [-1,1]]
   if all(j is not None and 'tight_'+str(j) in done and d.joint('turn_'+str(j)).qpos[0]>=7.9*pi for j in ids) and fits(d,p,f,off,1.2,2.5) and force[p,f]>.005:self.lock(d,f)
  if not set(SITES)<=done:return
  stable=all(fits(d,p,f,off,2,3) for f,(p,off) in SITES.items())
  free=not any(support(s,*SITES,'BH_palm','gear_motor','product_rotor','printed_link','sense_pad','product_f1','product_thumb') for s in HANDS)
  if self.sustained('rest',stable and free,2):self.emit(d,'rest')
  if 'rest' not in done:return
  obj='test30';height=d.body(obj).xpos[2]
  opposed=force[obj,'product_thumb']>.1 and force[obj,'sense_pad']>.1 and force[obj,'product_f1']>.1
  isolated=all(not val or k in ('product_thumb','sense_pad','product_f1','printed_link') for (a,k),val in force.items() if a==obj)
  if self.sustained('load',stable and opposed and isolated and height>.823,2):self.emit(d,'load')
  if 'load' in done and stable and height<.81 and force[obj,'world']>.05 and all(d.joint('product_'+f+'_flex').qpos[0]<-.05 for f in ['f1','f2','thumb']) and sum(force[obj,k] for k in ['product_thumb','product_f1','sense_pad','printed_link'])<.01:self.emit(d,'release')
