import json
import asyncio
import sys
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client

async def check():
    server = StdioServerParameters(command=sys.executable, args=["-m", "studio.mcp_lab"])
    async with stdio_client(server) as (r, w), ClientSession(r, w) as c:
        await c.initialize()
        assert "train_transfer" in [t.name for t in (await c.list_tools()).tools]
        for args, expected in [({}, ("next_pass", 36)), ({"force": 9}, ("rejected", "slip"))]:
            res = await c.call_tool("train_transfer", args)
            assert not res.isError and (res.structuredContent or json.loads(res.content[0].text))[expected[0]] == expected[1], str(res)[:160]
        print("MCP OK")

if __name__ == "__main__":
    asyncio.run(check())
