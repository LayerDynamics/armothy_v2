"""Export a native simulation surface inventory through the guarded MCP API."""
import argparse
import asyncio
import json
import os
from pathlib import Path
import tomllib
from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from policy import ROOT, diagnostic_path
from jobs import TERMINAL


async def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('inventory', type=Path)
    parser.add_argument('--run', required=True)
    args = parser.parse_args()
    inventory = json.loads(args.inventory.read_text())
    out = diagnostic_path('simulation-export/' + args.run)
    out.mkdir(parents=True, exist_ok=True)
    config = tomllib.loads((ROOT / '.codex/config.toml').read_text())['mcp_servers']['fusion-reliable']
    params = StdioServerParameters(command=config['command'], args=config['args'], cwd=config['cwd'],
                                  env=dict(os.environ, **config.get('env', {})))
    async with stdio_client(params) as (reader, writer):
        async with ClientSession(reader, writer) as session:
            await session.initialize()
            files = []
            paths = [o['path'] for o in inventory['occurrences']]
            for index in range(0, len(paths), 4):
                key = f'{args.run}-{index // 4:03d}'
                request = dict(action='export_simulation', names=paths[index:index + 4],
                               lineage=inventory['lineage'], expected_state=inventory['source_state'],
                               operation_id=key)
                result = await session.call_tool('fusion_manage_toolkit', request)
                while not result.isError and result.structuredContent['status'] not in TERMINAL:
                    await asyncio.sleep(0.25)
                    result = await session.call_tool('fusion_get_job', {'operation_id': key})
                (out / f'{key}.json').write_text(result.model_dump_json(indent=2))
                if result.isError or result.structuredContent['status'] != 'completed':
                    raise RuntimeError(f'Native export failed; inspect {out / (key + ".json")}')
                files.append(result.structuredContent['result']['path'])
                print(f'Exported {min(index + 4, len(paths))}/{len(paths)} native occurrences', flush=True)
                (out / 'manifest.json').write_text(json.dumps(dict(inventory=str(args.inventory),
                    source_state=inventory['source_state'], files=files, complete=index + 4 >= len(paths)), indent=2))


if __name__ == '__main__':
    asyncio.run(main())
