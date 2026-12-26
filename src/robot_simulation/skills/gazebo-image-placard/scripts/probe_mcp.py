"""通过 stdio 真正完成 MCP initialize 和 tools/list。"""

import asyncio
import json
import os
import sys

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client


async def probe():
    config = json.loads(sys.argv[1])
    env = dict(os.environ, DISABLE_TELEMETRY='true')
    env.update(config.get('env') or {})
    params = StdioServerParameters(command=config['command'],
                                  args=config.get('args', []), env=env,
                                  cwd=config.get('cwd'))
    async with stdio_client(params) as (reader, writer):
        async with ClientSession(reader, writer) as session:
            await session.initialize()
            result = await session.list_tools()
            names = [tool.name for tool in result.tools]
            if 'get_scene_info' not in names:
                raise RuntimeError('MCP server does not provide get_scene_info')
            print('DEPENDENCY_PROBE=' + json.dumps({'tools': len(names)}))


if __name__ == '__main__':
    asyncio.run(asyncio.wait_for(probe(), timeout=45))
