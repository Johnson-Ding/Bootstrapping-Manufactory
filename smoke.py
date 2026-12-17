"""End-to-end local test with a synthetic clip. No approval."""
import asyncio,sys,os,tempfile,subprocess
from pathlib import Path
from urllib.parse import urlsplit
import httpx
from mcp import ClientSession,StdioServerParameters
from mcp.client.stdio import stdio_client

async def check(home):
    params=StdioServerParameters(command=sys.executable,args=["server.py"],env={**os.environ,"FACTORY_HOME":home})
    async with stdio_client(params) as pipes,ClientSession(*pipes) as c:
        await c.initialize()
        print([t.name for t in (await c.list_tools()).tools])
        async def call(name,**kw):
            r=await c.call_tool(name,kw)
            assert not r.isError,r.content
            return r
        episodes=(await call("episode_demo")).structuredContent
        assert episodes["successes"]==1 and episodes["rounds"]==2
        token=dict(batch=episodes["batch"],trial=0,receipt=episodes["results"][0]["receipt"])
        assert (await call("episode_review",**token)).structuredContent["passed"]
        assert (await call("episode_review",**token,at_ms=650)).structuredContent["events"][0]["ms"]==650
        assert (await c.call_tool("episode_review",dict(token,receipt="f"*64))).isError
        summary=(await call("assembly02_report")).structuredContent
        assert summary["geometry"]=="incomplete" and summary["interfaces_passed"]==1
        assert (await call("runtime_check")).structuredContent["checks"]["robot"]
        url=(await call("open_upload")).content[0].text
        async with httpx.AsyncClient(timeout=90,trust_env=False) as h:
            assert (await h.get(url)).status_code==200
            assert (await h.post(url)).status_code==403
            r=await h.post(url,headers={"Origin":"http://"+urlsplit(url).netloc,"X-Ext":"mp4","X-Brief":"Assembly bench"},content=clip.read_bytes())
            r.raise_for_status()
        key=r.text.split()[-1]
        assert (await call("inspect_video",video_id=key)).content[-1].type=="image"
        import json
        brief=json.loads(Path("skills/manufactory-sim/references/multi-sku.json").read_text())
        args=dict(video_id=key,scale_basis="Estimated from example bench",fixtures=[dict(label="Bench",frame=1,x=.87,y=0,length=.94,width=2.25,height=.78,evidence="Synthetic fixture for protocol testing")])
        assert (await c.call_tool("draft_world",args)).isError
        review=(await call("scene_review",video_id=key,brief=brief)).structuredContent
        assert review["status"]=="needs_answers"
        args.update(scene_revision=review["revision"],decision="confirm",user_reply="Synthetic fixture only")
        assert (await c.call_tool("draft_world",args)).isError
        brief.update(goal="Inspect the synthetic bench only",sku_changeover="No variants",questions=[],acceptance="Check fixture placement only")
        review=(await call("scene_review",video_id=key,brief=brief)).structuredContent
        assert (await c.call_tool("draft_world",args)).isError
        args.update(scene_revision=review["revision"])
        res=await call("draft_world",**args)
        world=json.loads(res.content[0].text)
        assert world["status"]=="pending",world
        view=await call("world_view",world_id=world["world_id"],mode="mujoco")
        assert Path(view.content[0].text).read_bytes().startswith(b"\x89PNG")
        args={"world_id":world["world_id"],"revision":world["revision"]}
        assert "pending" in (await call("world_status",world_id=args["world_id"])).content[0].text
        check=(await call("task_preflight",**args,target="fixture_0",destination="fixture_0")).structuredContent
        assert check["verdict"]=="not_evaluated" and not check["can_start"] and not check["attempts"]
        assert {"world_pending","no_free_object","target_not_free","same_target_and_destination"} <= set(check["blockers"])
        assert (await c.call_tool("task_preflight",dict(args,revision="0"*16))).isError
        assert (await c.call_tool("deploy_sim",args)).isError
        print("PASS upload / frames / build / review / refused unapproved deployment")
with tempfile.TemporaryDirectory() as root:
    clip=Path(root)/'sample.mp4'
    subprocess.run(['ffmpeg','-v','error','-f','lavfi','-i','testsrc2=size=320x240:rate=12',
                    '-t','2','-c:v','mpeg4',str(clip)],check=True)
    asyncio.run(check(root))
