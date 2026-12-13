"""Call one typed repo MCP tool using the project's effective launch settings."""
import asyncio,json,os,sys,tomllib,uuid
from mcp import ClientSession,StdioServerParameters
from mcp.client.stdio import stdio_client
from policy import ROOT,configure_environment,runtime_path,within_repo,diagnostic_path
from jobs import TERMINAL
configure_environment()
def parse_arguments(raw,stdin=None):
    """Read inline JSON, guarded @file JSON, or explicit @- standard input."""
    if raw=='@-':
        return json.load(sys.stdin if stdin is None else stdin)
    return json.loads(within_repo(raw[1:]).read_text() if raw.startswith('@') else raw)

async def main():
    name=sys.argv[1];raw=sys.argv[2]
    args=parse_arguments(raw)
    cfg=tomllib.loads((ROOT/'.codex/config.toml').read_text())['mcp_servers']['fusion-reliable']
    out=diagnostic_path('mcp-calls')/uuid.uuid4().hex;out.mkdir(parents=True)
    (out/'request.json').write_text(json.dumps({'tool':name,'arguments':args},indent=2))
    print(json.dumps({'evidence':str(out)}),flush=True)
    async with stdio_client(StdioServerParameters(command=cfg['command'],args=cfg['args'],cwd=cfg['cwd'],env=dict(os.environ,**cfg.get('env',{})))) as (r,w):
        async with ClientSession(r,w) as s:
            await s.initialize()
            result=await s.call_tool(name,args)
            (out/'response.json').write_text(result.model_dump_json(indent=2))
            if '--wait' in sys.argv and not result.isError and 'operation_id' in args:
                count=0
                while result.structuredContent['status'] not in TERMINAL:
                    await asyncio.sleep(1);count+=1
                    result=await s.call_tool('fusion_get_job',{'operation_id':args['operation_id']})
                    (out/f'poll-{count:04d}.json').write_text(result.model_dump_json(indent=2))
            print(result.model_dump_json(indent=2),flush=True)
            if result.isError:raise RuntimeError('MCP tool returned an error; see response.json')
            if '--wait' in sys.argv and 'operation_id' in args and result.structuredContent['status'] not in {'completed','applied_verified','saved_reopened','exported_verified'}:
                raise RuntimeError('Native job did not succeed: '+result.structuredContent['status'])
if __name__=='__main__':asyncio.run(main())
