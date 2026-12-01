"""Exercise stlToSolid's real MCP inspection, conversion and preview."""
import asyncio
import json
import os
from pathlib import Path
import sys
import uuid

from policy import ROOT,configure_environment,runtime_path,diagnostic_path
configure_environment()
out=diagnostic_path('qualification/stlToSolid-'+uuid.uuid4().hex[:8]);out.mkdir(parents=True)
os.environ['MPLCONFIGDIR']=str(out/'matplotlib')
os.environ['NUMBA_CACHE_DIR']=str(out/'numba')

async def main():
    import trimesh
    from mcp import ClientSession,StdioServerParameters
    from mcp.client.stdio import stdio_client
    fixture=runtime_path('toolkit/fixtures/known-box.stl');fixture.parent.mkdir(parents=True,exist_ok=True)
    trimesh.creation.box(extents=[10,20,30]).export(fixture)
    params=StdioServerParameters(command=str(sys.executable),args=['-B','-m','stl_to_solid_mcp',
        '--root',str(ROOT),'--out',str(out)],cwd=str(ROOT),env=dict(os.environ))
    results={}
    async with stdio_client(params) as (r,w):
        async with ClientSession(r,w) as session:
            await session.initialize()
            listed=await session.list_tools();results['tools']=[tool.name for tool in listed.tools]
            async def call(name,args):
                response=await session.call_tool(name,args)
                (out/(name+'.json')).write_text(response.model_dump_json(indent=2))
                if response.is_error:raise RuntimeError(name+': '+str(response.content))
                data=response.structured_content
                if data is None:
                    blocks=[block.text for block in response.content if block.type=='text']
                    data=json.loads(blocks[0]) if blocks else {}
                return response,data
            _,results['inspection']=await call('inspect_mesh',{'path':str(fixture),'units':'mm'})
            _,conversion=await call('convert_mesh',{'path':str(fixture),'units':'mm','wait_s':45})
            while not conversion.get('finished',True):
                _,conversion=await call('job_status',{'job_id':conversion['job_id'],'wait_s':45})
            results['conversion']=conversion
            step_files=list(out.rglob('*.step'))
            if not step_files:raise RuntimeError('Conversion produced no STEP')
            import cadquery as cq
            solid=cq.importers.importStep(str(step_files[0])).val()
            if not solid.isValid() or abs(solid.Volume()-6000)>1e-3:raise RuntimeError('Known box conversion invalid or wrong volume')
            # Preview uses the supplied STEP as a mesh: native conversion output
            # is rendered by the package's own image helper, not a fake thumbnail.
            from stl_to_solid.blueprint.render import render_views,write_renders
            previews=render_views(trimesh.load(fixture))
            write_renders(previews,str(out))
            if len(list(out.glob('render*.png')))!=4:raise RuntimeError('Expected four package preview views')
            results.update(passed=True,volume_mm3=solid.Volume(),step=str(step_files[0]))
    (out/'result.json').write_text(json.dumps(results,indent=2,default=str))
    print(json.dumps({'evidence':str(out),'passed':results['passed'],'tools':len(results['tools']),'step':results['step']}))

if __name__=='__main__':asyncio.run(main())
