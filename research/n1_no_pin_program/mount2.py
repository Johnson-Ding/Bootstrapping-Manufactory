"""Place the last pair only after the completed unloaded flex cycle."""
from runtime import Request
from goal_harness import logrot,rotation
import numpy as np
def screw(f,b,o,status):
    h=o.hands['left']
    p=b.phase
    first=b.stage=='seat2'
    hold=[.141,.308,.189]
    def move(n,x,r,grip=hold,speed=145,dwell=105):
        a=b.move(o,'fit_fast_'+n,x,side='left',rot=r,grip=grip[0],speed=speed,dwell=dwell,aux={'head':[0.,.94],'opposition':[.45,0.],'product':[-.245,0.,-.245,0.]},watch='')
        a.goal.grip[:]=grip
        return a
    def stop(reason):
        b.reason=reason
        return Request('blocked',reason,(p,status))
    if p=='fit_fast_high' and status=='timeout':return move('high',f.base+[59.,81.,157.],[.01,.023,1.10],speed=72)
    if status!='achieved':return stop(p+' '+status)
    if not first:
        seat=f.base+[9.8,21.2,0.]
        wrist=logrot(rotation([0.,0.,-2.14])@rotation([-.231,.126,0.]))
        tcp=seat-rotation(wrist)@[-22.4,4.27,-24.]
        if p=='fit_fast_in':return move('high',tcp+[-16,-13,156],wrist)
        if p=='fit_fast_high':return move('above',tcp+[0,0,130],wrist,speed=108)
        if p=='fit_fast_above':
            R=logrot(rotation([0.,0.,-2.14])@rotation([-0.429,0.244,0.]))
            return move('install',seat+[-0.45,1.06,131.]-rotation(R)@[-21.1,5.14,-23.88],R,speed=32,dwell=190)
        if p=='fit_fast_install':return move('open_tip',h.xyz,logrot(h.R),[.09,.308,.13],20,355)
        if p=='fit_fast_open_tip':return move('check',h.xyz+[-21,-8,66],logrot(h.R),[.06,.308,.105],96,160)
        return stop('inspect release')
    if p=='fit_fast_in':return move('turn',f.base+[8,23,200],[.14,.01,-.21])
    wrist=logrot(rotation([0,0,1.10])@rotation([.041,.012,.0]))
    seat=f.base+[48.8,49.2,0.]
    tcp=seat-rotation(wrist)@[-23.65,-.1,-22.6]
    if p=='fit_fast_turn':return move('high',tcp+[9,7,151],wrist)
    if p=='fit_fast_high':return move('above',tcp+[4,7,15],wrist,speed=103)
    if p=="fit_fast_above":
        tilt=logrot(rotation([0,0,1.108])@rotation([.049,.069,0.]))
        return move('install',seat+[-.26,-.34,3.55]-rotation(tilt)@[-24.42,1.55,-21.97],tilt,speed=24,dwell=180)
    if p=='fit_fast_install':
        return move('open_tip',h.xyz,logrot(h.R),[.093,.308,.07],19,240)
    if p=='fit_fast_open_tip':
        return move('check',h.xyz+[4,12,86],logrot(h.R),[.06,.308,.13],85,185)
    # Reach the outer edge of the sensor with one fingertip for the powered test.
    def probe(s,offset,ang=0.,speed=100,dwell=140,flex=0.):
        if getattr(f,'probe_retry',False) and s in ('touch','bend','release'):
            offset=np.asarray(offset)+[0.,f.probe_shift,0.]
        a=move('module_'+s,f.base+offset,[0,0,ang],[-.16,-.16,-.16],speed,dwell)
        a.goal.aux['opposition']=[0.,0.]
        a.goal.aux['product'][1]=flex
        return a
    if p=="fit_fast_check" and first:return probe("clear",[47,69,199],.35)
    if p=='fit_fast_module_clear':return probe('over',[53.,-34.,168],.58)
    if p=='fit_fast_module_over':return probe('near',[53.,-34.,137.],.58,speed=48)
    if p=='fit_fast_module_near':return probe('test',[53.,-34.,136.2],.58,speed=15,dwell=180)
    if p=='fit_fast_module_test':return probe('touch',[51.,-30.2,134.1],.58,13,215)
    if p=='fit_fast_module_touch':return probe('bend',[51.,-30.2,134.1],.58,8,215,.145)
    if p=='fit_fast_module_bend':return probe('release',[51.,-30.2,134.1],.58,8,212)
    if p=='fit_fast_module_release':return probe('up',[51.,-35.,187.],.58,68,150)
    if p=='fit_fast_module_up':return probe('swing',[-90,65,233],.28,134)
    if p=='fit_fast_module_swing':
        if getattr(b,'program_mode',False) and not {'touch','bend','straighten'}<=b.evidence.keys():
            if getattr(f,'probe_retry',False) or max(h.load)>.1 or 'pad' not in b.evidence:
                return stop('module probe incomplete before F2 drive')
            # Only re-approach with the hand already raised and unloaded.
            f.probe_retry=True
            f.probe_shift=.45 if 'touch' not in b.evidence else -.25
            return probe('clear',[47,69,199],.35)
        b.stage='seat3'
        return move('escape',[255.,139.,1010.],[0,-.23,-.27],[-.16]*3,145,110)
    return stop('inspect F2 wrist')
