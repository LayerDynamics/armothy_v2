"""Real SDK client tests for the installed stdio server; never calls native writes."""
import asyncio,json,sys
from pathlib import Path
from mcp import ClientSession,StdioServerParameters
from mcp.client.stdio import stdio_client
async def main():
    root=Path(__file__).resolve().parent
    async with stdio_client(StdioServerParameters(command=sys.executable,args=[str(root/'server.py')])) as (r,w):
        async with ClientSession(r,w) as s:
            init=await s.initialize();tools=await s.list_tools()
            names=[t.name for t in tools.tools]
            required={'fusion_get_session','fusion_inspect_geometry','fusion_capture_views','fusion_measure_geometry',
                'fusion_check_interference','fusion_check_motion','fusion_manage_toolkit','fusion_recover_diagnostic'}
            assert required.issubset(names)
            assert not any('execute_script' in name for name in names)
            invalid=await s.call_tool('fusion_apply_changes',{'operation_id':'invalid-test'})
            assert invalid.isError
            unknown=await s.call_tool('fusion_get_job',{'operation_id':'missing-protocol-test'})
            assert unknown.isError
            print(json.dumps({'server':init.serverInfo.model_dump(),'tools':names,'initialize':'passed','tools_list':'passed','invalid_write_rejected':'passed','unknown_job_error':'passed','native_calls':0},indent=2))
asyncio.run(main())
