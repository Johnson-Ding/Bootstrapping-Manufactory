"""Build the bundled example without credentials, downloads or video."""
import os, argparse, json, webbrowser
from pathlib import Path
import server
from server import ROOT, Fixture, build, sim, world_view

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--native',action='store_true',help='Only render MuJoCo')
    parser.add_argument('--open',action='store_true',help='Open the preview in a browser')
    parser.add_argument('--equipment',action='store_true',help='Include the configured robot (default BH-03i)')
    args=parser.parse_args()
    if args.equipment and "FACTORY_ROBOT" not in os.environ:
        server.ROBOT=server.DEMO_ROBOT
    if not args.equipment:
        server.ROBOT=Path(__file__).resolve().parent/'robot/empty.xml'
    import secrets
    p=ROOT/secrets.token_hex(8)
    p.mkdir(parents=True,mode=0o700)
    (p/'assets').mkdir()
    (p/'sources.json').write_text('[]')
    (p/'brief.md').write_text('Factory layout. Inspect the print bed, workpieces and tools. All workpieces are fixed proxies. No actuation.')
    # World only. The selected robot and its sensors come from server.build.
    fixtures=[
        ('Bench',.82,0,.88,1.65,.76,0),
        ('Printer base',.99,.52,.40,.41,.07,.76),
        ('Print bed',.99,.52,.32,.32,.015,.83),
        ('Printer back',1.18,.52,.02,.41,.37,.83),
        ('Printer post A',.805,.33,.03,.03,.37,.83),
        ('Printer post B',.805,.71,.03,.03,.37,.83),
        ('Printer roof',.99,.52,.40,.41,.025,1.20),
        ('Printed link',.96,.52,.085,.032,.025,.845),
        ('Palm',.65,0,.144,.114,.032,.76),
        ('Prefabricated F1',.86,-.08,.125,.04,.04,.76),
        ('Prefabricated thumb',.86,.08,.125,.04,.04,.76),
        ('F2 motor',.70,.19,.04,.04,.04,.76),
        ('F2 pin',.78,.19,.05,.012,.012,.76),
        ('F2 pad',.86,.19,.035,.03,.014,.76),
        ('Driver',.84,-.42,.24,.065,.065,.76),
        ('Driver bit',.665,-.42,.11,.012,.012,.7865),
        ('Screw tray',.84,-.26,.17,.09,.025,.76),
        ('Load test station',.81,-.64,.19,.16,.035,.76)]
    if not args.equipment:
        fixtures[8:14]=[
            ('Assembly fixture',.71,0,.24,.21,.032,.76),
            ('Inspection block',.72,0,.10,.085,.045,.792),
            ('Parts bin',.86,.19,.17,.09,.025,.76)]
    items=[Fixture(label=label,x=x,y=y,length=l,width=w,height=h,bottom=z,frame=1,evidence='Fixed layout estimate')
           for label,x,y,l,w,h,z in fixtures]
    build(p,items,'Illustrative dimensions, no video calibration.')
    spec=json.loads((p/'spec.json').read_text())
    for entry in spec['objects']:entry['refs']=['estimate']
    (p/'spec.json').write_text(json.dumps(spec,indent=2))
    sim('review',p)
    rev,state=sim('status',p).split()
    print(p.name,rev,state,flush=True)
    if state=='blocked':raise RuntimeError((p/'reviews'/rev/'audit.json').read_text())
    view=Path(world_view(p.name,'mujoco' if args.native else 'both'))
    print(p/"reviews"/rev/"review.html")
    print(view)
    if args.open:webbrowser.open(view.as_uri())
if __name__=='__main__':main()
