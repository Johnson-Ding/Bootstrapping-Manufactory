"""Place the observed blue block within the opposing pads, then withdraw."""
from goal_harness import logrot,rotation,norm
from runtime import Request
import numpy as np

def run(f,b,o,status):
    p=b.phase
    h=o.hands['right']
    prod=[-.245,0.,-.245,0.]
    free=[-.175]*3
    hold=[-.063,-.063,-.045]
    def stop(reason):
        b.reason=reason
        return Request('blocked',reason,(p,status))
    def move(name,x,rot=(0,0,0),grip=hold,speed=139,dwell=145,head=(-.25,.97),product=prod):
        a=b.move(o,'fit_load_'+name,x,side='right',rot=rot,grip=grip[0],speed=speed,dwell=dwell,aux={'head':list(head),'power':[0.],'product':list(product)},watch='')
        a.goal.grip[:]=grip
        return a
    if p=='fit_load_down' and status=='timeout':
        return move('unload',h.xyz+[0,0,32],grip=free,speed=48)
    if p=='fit_load_unload':
        return move('edge',h.xyz+[-1.,-.85,-32.],[0,-.095,0],free,32)
    if p=='fit_load_edge':
        return move('close',h.xyz,logrot(h.R),speed=28,dwell=220)
    if status!='achieved' and not (p=='fit_load_close' and min(h.load)>.25):return stop(p+' '+status)
    if p=='fit_tool_f2_stow_rest':
        b.stage='load'
        return move('look',[270,-359,1045],[0,-.23,0],free,head=(-.32,1.04))
    if p=='fit_load_look':
        w=o.points.get('weight')
        if w is None or abs(w[2]-800)>2 or w[1]>-120:return stop('need bench top in view')
        f.tray=f.w=w.copy()
        return move('over',f.w+[0.,0.,122],grip=free)
    if p=='fit_load_over':
        return move('down',f.w+[0.,0.,30],grip=free,speed=62)
    if p=='fit_load_down':
        return move('close',h.xyz,speed=28,dwell=220)
    if p=='fit_load_close':
        if h.load[2]<.1 and h.flex[2]-hold[2]>-.008:return stop('check block')
        return move('lift',h.xyz+[0,0,35],logrot(h.R),speed=46,dwell=130)
    if p=='fit_load_lift':
        if h.load[2]<.15 or max(h.load[:2])<.12:return stop('lost block opposition')
        return move('high',h.xyz+[0,0,211],logrot(h.R),speed=115,head=(0,.94))
    wrist=logrot(rotation([0,0,-.047])@rotation([0,-.094,0]))
    target=f.base+[1.6,-3.50,134.96]-rotation(wrist)@[-2.3,0.,-37.2]
    if p=='fit_load_high':
        return move('over_palm',target+[0,0,62],wrist,head=(0,.94))
    if p=='fit_load_over_palm':
        return move('present',target,wrist,speed=54,head=(0,.94),product=[-.245,0.,-.245,0.])
    def transfer(name,dy,command,dwell=200,grip=hold):
        return move('test_'+name,h.xyz+[0,dy,0],logrot(h.R),grip,12,dwell,(0,.94),[*command,0.])
    if p=='fit_load_present':return transfer('near',0.,[-.068,0.,-.145])
    if p=='fit_load_test_near':return transfer('light',0.,[-.051,0.,-.100])
    pressure=[-.046,.013,-.088]
    if p=='fit_load_test_light':return transfer('seat',0.,pressure,200,[-.080,-.080,-.079])
    if p=='fit_load_test_seat':return transfer('free',0.,pressure,275,free)
    if p=='fit_load_test_free':
        return move('test_observe',h.xyz+[0.,0.,85.],logrot(h.R),free,109,480,(0.,.94),[*pressure,0.])
    if p=='fit_load_test_observe':return transfer('balance',0.,[-.046,.013,-.088],2600,free)
    if p=='fit_load_test_balance':return transfer('watch',0.,pressure,5950,free)
    if p=='fit_load_test_watch':
        return move('return_down',target,wrist,free,61,130,(0.,.94),[*pressure,0.])
    if p=='fit_load_return_down':
        return transfer('take',0.,pressure,231,hold)
    if p=='fit_load_test_take':
        if h.load[2]<.15 or max(h.load[:2])<.12:return stop('recheck grip')
        return transfer('open',0.,[-.19,-.021,-.215],310,hold)
    if p=='fit_load_test_open':
        return move('return_up',h.xyz+[0.,0.,77.],logrot(h.R),hold,85,150,(0.,.94),[-.21,-.069,-.21,0.])
    returning=[-.21,-.063,-.21,0.]
    if p=='fit_load_return_up':
        return move('return_tray',f.tray+[-9,0,227],[0,-.094,0],hold,145,115,(-.32,1.),returning)
    if p=='fit_load_return_tray':
        return move('return_lower',f.tray+[-9,0,43.],[0,-.094,0],hold,100,105,(-.32,1.),returning)
    if p=='fit_load_return_lower':
        return move('return_release',h.xyz,logrot(h.R),free,29,470,(-.32,1.),returning)
    if p=='fit_load_return_release':
        return move('return_clear',h.xyz+[0,0,125],logrot(h.R),free,112,350,(-.32,1.),returning)
    if p=='fit_load_return_clear':return Request('submit','development release complete',(p,status))
    return stop('check load')
