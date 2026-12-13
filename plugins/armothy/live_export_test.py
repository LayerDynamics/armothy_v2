"""Test the plugin launch path and a diagnostic STL export from a verified baseline."""
import asyncio,hashlib,json,os,struct,sys,time,uuid
from pathlib import Path
from mcp import ClientSession,StdioServerParameters
from mcp.client.stdio import stdio_client
from policy import ROOT,LINEAGE,configure_environment,diagnostic_path,within_repo
from jobs import TERMINAL
configure_environment()

async def main():
    baseline=json.loads(within_repo(sys.argv[1]).read_text())
    path=sys.argv[2]
    matches=[i for i,o in enumerate(baseline['signature']['occurrences']) if o['path']==path]
    assert len(matches)==1,'Select exactly one recorded occurrence path'
    run=uuid.uuid4().hex;out=diagnostic_path('live-export')/run;out.mkdir(parents=True)
    print(json.dumps({'evidence':str(out)}),flush=True)
    env=dict(os.environ);env.pop('FUSION_MCP_URL',None)
    # Exercise the actual plugin entry point without the direct server env override.
    params=StdioServerParameters(command=sys.executable,args=['-B',str(ROOT/'plugins/armothy/launch.py')],cwd=str(ROOT),env=env)
    async with stdio_client(params) as (r,w):
        async with ClientSession(r,w) as client:
            await client.initialize();counter=0
            async def call(name,args):
                nonlocal counter
                counter+=1;stem=out/f'{counter:03d}-{name}'
                stem.with_suffix('.request.json').write_text(json.dumps(args,indent=2))
                result=await client.call_tool(name,args)
                stem.with_suffix('.response.json').write_text(result.model_dump_json(indent=2))
                assert not result.isError,result.content
                return result.structuredContent
            selection=await call('fusion_inspect_assembly',dict(lineage=LINEAGE,offset=matches[0],limit=1))
            assert selection['state']==baseline['state']
            occurrence=selection['occurrences'][0]
            assert occurrence['fullPathName']==path
            args=dict(lineage=LINEAGE,expected_state=selection['state'],operation_id=run+'_export',
                      entity_token=occurrence['entity_token'],path=str(out/'diagnostic-bushing.stl'))
            job=await call('fusion_export_stl',args);deadline=time.monotonic()+300
            while job['status'] not in TERMINAL:
                assert time.monotonic()<deadline,'Poll the recorded operation ID; never blindly retry'
                await asyncio.sleep(2)
                job=await call('fusion_get_job',{'operation_id':args['operation_id']})
            assert job['status']=='exported_verified',job
            raw=Path(args['path']).read_bytes();triangles=struct.unpack_from('<I',raw,80)[0]
            assert len(raw)==84+triangles*50 and triangles>0
            assert hashlib.sha256(raw).hexdigest()==job['result']['sha256']
            after=await call('fusion_verify_assembly',dict(lineage=LINEAGE,expected_state=baseline['state']))
            assert after['matches_expected']
            result=dict(passed=True,plugin_launch=True,occurrence=path,export=job['result'],
                        assembly_signature_preserved=True,state=after['state'])
            (out/'result.json').write_text(json.dumps(result,indent=2))
            print(json.dumps(result,indent=2),flush=True)

if __name__=='__main__':asyncio.run(main())
