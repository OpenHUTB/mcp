"""Local MCP task API. The task worker owns the AirSim control loop."""

import asyncio
from contextlib import asynccontextmanager
from typing import Any, Literal

from mcp.server.mcpserver import MCPServer

if __package__:
    from .task_api import SHUTDOWN_TIMEOUT, Tasks
else:
    from task_api import SHUTDOWN_TIMEOUT, Tasks


tasks = Tasks()


@asynccontextmanager
async def lifespan(_server):
    try:
        yield {}
    finally:
        with tasks.lock:
            active = tasks.active
        if active is not None:
            tasks.cancel(active[0])
            deadline = asyncio.get_running_loop().time() + SHUTDOWN_TIMEOUT
            while active[1].poll() is None and asyncio.get_running_loop().time() < deadline:
                await asyncio.sleep(0.1)


server = MCPServer("Town10HD VLN", lifespan=lifespan)


@server.tool(structured_output=True)
def start_vln_task(instruction: str, target_profile: Literal["pier", "court", "fountain"] | None = None,
                   cloud_budget: int = 8, device: Literal["auto", "cpu", "cuda"] = "auto",
                   map_prior: str | None = None, auto_map_prior: bool = True,
                   navigation_mode: Literal["open", "map_only"] = "open",
                   standoff_m: float | None = None) -> dict[str, Any]:
    """Start open VLN or use map_only to fly to a catalog place without visual search."""
    return tasks.start(instruction, target_profile, cloud_budget, device, map_prior, auto_map_prior,
                       navigation_mode, standoff_m)


@server.tool(structured_output=True)
def get_vln_task_status(task_id: str) -> dict[str, Any]:
    """Read search progress, terminal result and log paths for a VLN task."""
    return tasks.status(task_id)


@server.tool(structured_output=True)
def cancel_vln_task(task_id: str) -> dict[str, Any]:
    """Request cooperative cancellation. Poll status to confirm brake and hover."""
    return tasks.cancel(task_id)


if __name__ == "__main__":
    server.run(transport="stdio")
