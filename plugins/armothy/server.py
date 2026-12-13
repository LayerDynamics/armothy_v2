"""Typed reliability tools over Autodesk's built-in Fusion MCP. No second CAD server."""
import asyncio,hashlib,json,os,time,uuid
from pathlib import Path
import httpx,jsonschema
from mcp import ClientSession
from mcp.client.streamable_http import streamable_http_client
from mcp.server import Server
from mcp.server.stdio import stdio_server
from mcp.types import Tool,TextContent,CallToolResult
from contracts import TOOLS,BY_NAME
from jobs import Jobs,TERMINAL
from connection import endpoint
ROOT=Path(__file__).resolve().parent
from policy import ROOT as REPO_ROOT, runtime_path, configure_environment, within_repo
configure_environment()
STATE=runtime_path('fusion-mcp')
REPLIES=STATE/'responses';REPLIES.mkdir(parents=True,exist_ok=True)
LEDGER=Jobs(STATE/'jobs.sqlite3')
URL=endpoint()
server=Server('fusion-reliable');pending={}
def error_message(error):
    """Expose the actual transport failure hidden by SDK task-group wrappers."""
    if isinstance(error, BaseExceptionGroup):
        return '; '.join(error_message(child) for child in error.exceptions)
    return type(error).__name__ + ': ' + str(error)
MAX_FAILED_RESPONSES = 25


def _cleanup_response_files(response_path, failed=False):
    """Remove per-call temp files after reading, or retain at most N failed calls."""
    targets = (
        response_path,
        response_path.with_suffix('.request.json'),
        response_path.with_suffix('.progress.json'),
    )
    if not failed:
        for p in targets:
            try:
                p.unlink(missing_ok=True)
            except OSError:
                pass
        return
    # Rotate retained failed calls so responses/ never grows unbounded.
    try:
        req_files = sorted(
            REPLIES.glob('*.request.json'),
            key=lambda p: p.stat().st_mtime,
            reverse=True,
        )
        for stale_req in req_files[MAX_FAILED_RESPONSES:]:
            stem = stale_req.name.removesuffix('.request.json')
            for suffix in ('.request.json', '.progress.json', '.json'):
                try:
                    (REPLIES / (stem + suffix)).unlink(missing_ok=True)
                except OSError:
                    pass
    except OSError:
        pass


async def native_call(name,args):
    response_path=REPLIES/(uuid.uuid4().hex+'.json')
    # The local path is fixed by this installation, never supplied by model arguments.
    source_hash=hashlib.sha256(b''.join((ROOT/p).read_bytes() for p in
        ('native.py','geometry.py','fusion_camera_compat.py','toolkit_native.py','simulation_export.py','toolkit_fixtures.py','toolkit_inventory.py','policy.py','assembly.py','jobs.py','../../CAD/fusion_release.py','../../CAD/UR_Coaxial/phase2_remediation.py'))).hexdigest()
    response_path.with_suffix('.request.json').write_text(json.dumps({'tool':name,'arguments':args,'started_at':time.time(),'source_hash':source_hash}))
    script=f'''def run(_context):
    import sys, json, importlib, time, adsk
    from pathlib import Path
    trace = Path({str(response_path.with_suffix('.progress.json'))!r})
    trace.write_text(json.dumps({{'phase':'bootstrap', 'time':time.time()}}))
    sys.dont_write_bytecode = True
    # Prefer the maintained checkout over a previously loaded host installation.
    if {str(ROOT)!r} in sys.path: sys.path.remove({str(ROOT)!r})
    sys.path.insert(0, {str(ROOT)!r})
    already_loaded = 'native' in sys.modules
    if not already_loaded:
        # The first invocation owns the persistent native event handlers.
        # Fusion otherwise unloads imported modules when the script returns.
        adsk.autoTerminate(False)
    import native
    if already_loaded and (getattr(native, '_armothy_source_hash', None) != {source_hash!r}
                           or Path(native.__file__).resolve() != Path({str(ROOT/'native.py')!r})):
        # A retained controller may predate the indexed ledger API. Inspect
        # its durable rows before reloading; never assume an old instance has
        # methods added by the source update we are trying to load.
        with native.ledger.connect() as connection:
            active = any(json.loads(row[0]).get('status') not in
                         set({tuple(sorted(TERMINAL))!r}) | {{'queued'}}
                         for row in connection.execute('SELECT data FROM jobs'))
        if native.handlers or active or native.deferred:
            raise RuntimeError('Native update deferred until pending operations finish')
        adsk.autoTerminate(False)
        native.deferred.clear()
        native.app.unregisterCustomEvent(native.EVENT)
        for module in ('policy','jobs','assembly','geometry','fusion_camera_compat','toolkit_native','simulation_export','toolkit_fixtures','toolkit_inventory'):
            if module in sys.modules: importlib.reload(sys.modules[module])
        native = importlib.reload(native)
    native._armothy_source_hash = {source_hash!r}
    trace.write_text(json.dumps({{'phase':'dispatch', 'time':time.time(), 'runtime_id':native.BOOT, 'deferred':len(native.deferred)}}))
    native.write_response({str(response_path)!r}, {name!r}, json.loads({json.dumps(args)!r}))
'''
    failed=True
    try:
        async with httpx.AsyncClient(timeout=httpx.Timeout(20,read=180)) as http:
            async with streamable_http_client(URL,http_client=http) as (r,w,_):
                async with ClientSession(r,w) as session:
                    await session.initialize()
                    # The retained native controller owns deferred edit/save events.
                    # Its bootstrap must be a writable script even when the first
                    # typed request is a read. Handler schemas still bound every
                    # request; no caller code is accepted by this MCP.
                    result=await session.call_tool('fusion_mcp_execute',{'featureType':'script','object':{'script':script,'readOnly':False}})
                    if response_path.exists():
                        data=json.loads(response_path.read_text())
                        failed=False
                        return data
                    raise RuntimeError('Native server did not write a result: '+str(result)[:2000])
    finally:
        _cleanup_response_files(response_path, failed=failed)
async def dispatch_job(name,args):
    key=args['operation_id']
    try: await native_call(name,args)
    except Exception as e:
        # A lost HTTP reply does not prove the kernel failed or stopped.
        j=LEDGER.get(key)
        if j['status'] not in TERMINAL: LEDGER.update(key,transport_error=error_message(e),next_action='Poll this job. If still queued, retry the identical request or cancel it. Never use a new ID to retry.')
    finally: pending.pop(key,None)
@server.list_tools()
async def list_tools():return [Tool(**t) for t in TOOLS]
@server.call_tool()
async def call_tool(name,arguments):
    try:
        if name not in BY_NAME:raise ValueError('Unknown tool')
        jsonschema.Draft202012Validator(BY_NAME[name]['inputSchema']).validate(arguments)
        if 'path' in arguments:within_repo(arguments['path'])
        if name=='fusion_get_job':v=LEDGER.public(arguments['operation_id'])
        elif name=='fusion_cancel_job':v=LEDGER.cancel(arguments['operation_id'])
        elif 'operation_id' in arguments:
            v,_=LEDGER.submit(arguments['operation_id'],name,arguments)
            key=arguments['operation_id']
            if v['status']=='queued' and key not in pending:pending[key]=asyncio.create_task(dispatch_job(name,arguments))
        else:v=await native_call(name,arguments)
        return CallToolResult(content=[TextContent(type='text',text=json.dumps(v))],structuredContent=v,isError=bool(v.get('isError',False)))
    except Exception as e:return CallToolResult(content=[TextContent(type='text',text=error_message(e))],isError=True)
async def main():
    async with stdio_server() as (r,w):await server.run(r,w,server.create_initialization_options())
if __name__=='__main__':asyncio.run(main())
