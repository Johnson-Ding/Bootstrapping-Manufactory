"""Isolated high-level policy. Receive permitted features, pick a bounded action."""
import hashlib,json,os,subprocess,tempfile,time
from pathlib import Path
import numpy as np
import threading,queue
CLEANED=queue.SimpleQueue()

def reap(proc,tmp,started,identity):
    mark=time.monotonic()
    try:
        if proc.poll() is None:
            proc.terminate()
            try:proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        proc.stdout.close()
        if not proc.stdin.closed:proc.stdin.close()
    finally:
        tmp.cleanup()
        CLEANED.put(dict(call_id=identity,cleanup_s=time.monotonic()-mark,closed_s=time.monotonic()-started))

def log_cleanup(note):
    while True:
        try: event=CLEANED.get_nowait()
        except queue.Empty:return
        note("policy_cleanup",**event)


MODEL='gpt-6.3-astra'

def choose(o,phase,last,choices,poll=lambda:False,telemetry=None):
    # No file references, session history, simulator or judge data in this packet.
    packet=dict(optional_skill=(Path(__file__).parent/"skills/astra-assembly/SKILL.md").read_text(),system0=telemetry,ms=o.ms,stage=phase,feedback=last,
                seen={k:v for k,v in o.points.items() if not k.startswith('screw') or phase!='pin'},palm_pixels=o.palms,
                hands={k:dict(xyz=s.xyz,R=s.R,flex=s.flex,load=s.load) for k,s in o.hands.items()},
                actions=choices)
    prompt="""Choose one action for a simulated assembly robot from the current sensor snapshot. No tools. Only a numerical action index. Units mm, N, radians. The printer is in +X. To retrieve the upright printed link, clear the left hand, insert the scraper beside the print, then use blade contact to move it toward -X and remove it. Prefer stable grip and clearance. On slip or blocked motion choose a safe recovery or a different route. Arms, joint limits, servo, actual grasp checks and collision checks remain local. Do not claim success. Input: """+json.dumps(packet,default=lambda v:np.asarray(v).round(4).tolist(),allow_nan=False)
    if phase in ('link','pin','pad','test','screw'):
        prompt="Choose an index for an assembly robot. Only use the sensor snapshot, hand encoders, pad loads and task information supplied. No tools. Preserve grip, minimize jamming, prioritize clearance and supported incremental insertion. Millimeters, radians, newtons. Return one choice. "+json.dumps(packet,default=lambda v:np.asarray(v).round(4).tolist(),allow_nan=False)
    if telemetry:
        prompt='Use System0 history to assess progress, slip, obstruction and tracking. Residual is network output, trim is commanded minus servo flex. Ignore unavailable pressure. '+prompt
    schema=dict(type='object',properties={'index':dict(type='integer',enum=list(range(len(choices))))},required=['index'],additionalProperties=False)
    before=time.monotonic()
    tmp=tempfile.TemporaryDirectory()
    proc=None
    try:
        directory=tmp.name
        path=Path(directory)/'choice.json'
        path.write_text(json.dumps(schema))
        args=['codex','exec','--ignore-user-config','--ephemeral','--skip-git-repo-check','-s','read-only','-m',MODEL,'-c','model_reasoning_effort="high"' if phase=='pin' else 'model_reasoning_effort="medium"','-c','web_search="disabled"','--output-schema',str(path),'--json']
        for feature in ('shell_tool','multi_agent','plugins','apps','memories','browser_use','in_app_browser','js_repl'):
            args.extend(['--disable',feature])
        env={k:os.environ[k] for k in ('HOME','PATH','LANG','TMPDIR','CODEX_HOME','HTTPS_PROXY','HTTP_PROXY','ALL_PROXY','NO_PROXY','https_proxy','http_proxy','all_proxy','no_proxy','SSL_CERT_FILE') if k in os.environ}
        # Use the OS proxy settings when CLI network defaults differ.
        from urllib.request import getproxies
        for key,value in getproxies().items():
            if key in ('http','https') and value.startswith('http://127.0.0.1:'):
                env.setdefault(key.upper()+'_PROXY',value)
        log=dict(call_id=time.monotonic_ns(),skill='astra-assembly',skill_sha=hashlib.sha256(packet['optional_skill'].encode()).hexdigest(),requested_model=MODEL,system0=telemetry,packet_sha=hashlib.sha256(prompt.encode()).hexdigest(),options=choices)
        try:
            import select
            log['launch_at_s']=time.monotonic()-before
            proc=subprocess.Popen(args+['-'],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.DEVNULL,cwd=directory,env=env)
            log['spawned_at_s']=time.monotonic()-before
            proc.stdin.write(prompt.encode())
            proc.stdin.close()
            events=[]
            buf=b""
            while not events or events[-1]['type']!='turn.completed':
                if poll(): raise RuntimeError('cancelled')
                if time.monotonic()-before>(90 if phase=="pin" else 55): raise TimeoutError
                if not select.select([proc.stdout],[],[],.1)[0]:continue
                block=os.read(proc.stdout.fileno(),65536)
                if not block: raise RuntimeError('CLI ended before completion')
                buf+=block
                *lines,buf=buf.split(b'\n')
                events.extend(map(json.loads,lines))
                if any(x['type']=='turn.failed' for x in events):raise RuntimeError('model unavailable')
                for event in events:
                    if event.get('item',{}).get('type')=='agent_message' and event.get('item',{}).get('text'):
                        log.setdefault('first_message_s',time.monotonic()-before)
            log['turn_completed_s']=time.monotonic()-before
            if any(x.get('item',{}).get('type') not in (None,'agent_message','reasoning') for x in events):raise RuntimeError('non-message output')
            reply=[x['item']['text'] for x in events if x['type']=='item.completed' and x['item']['type']=='agent_message'][-1]
            index=json.loads(reply)['index']
            assert type(index)==int and 0<=index<len(choices)
            log.update(source='codex_exec',index=index,thread=events[0]['thread_id'],usage=events[-1].get('usage'))
        except (subprocess.SubprocessError,ValueError,RuntimeError,KeyError,IndexError,AssertionError,OSError) as exc:
            log.update(source='local_fallback',index=0,error=type(exc).__name__)
        log['elapsed_s']=time.monotonic()-before
        return log
    finally:
        if proc is None:tmp.cleanup()
        else:threading.Thread(target=reap,args=(proc,tmp,before,log['call_id'])).start()
