"""Opt-in stdio server for the analytic toy cell. No network or hardware."""
import json
from pathlib import Path
import subprocess
from mcp.server.fastmcp import FastMCP

app = FastMCP("Manufactory Studio")

@app.tool()
def train_transfer(mass: int = 360, mu: int = 32, offset: int = 0,
                   limit: int = 19, force: int = 15) -> dict:
    """Toy paired trial. Mass 100–600 g, friction x100 18–65, offset ±25 mm,
    limit 8–24 N, demonstration 2–24 N. Returns a Studio snapshot or rejection."""
    cfg = dict(mass=mass, mu=mu, offset=offset, limit=limit, force=force)
    proc = subprocess.run(["node", str(Path(__file__).with_name("cli.js"))],
                          input=json.dumps(cfg), capture_output=True, text=True, timeout=10)
    if proc.returncode:
        raise ValueError("Invalid input or local runner unavailable")
    return json.loads(proc.stdout)

if __name__ == "__main__":
    app.run()
