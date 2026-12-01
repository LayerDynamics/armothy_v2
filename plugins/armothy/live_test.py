"""Qualify the configured repo MCP against the canonical, open Fusion design.

All calls cross stdio MCP. The only test edit is a uniquely named root attribute.
Requests and replies are retained before/after every call so recovery uses the
same operation IDs. No geometry, joints, parameters, or visibility are changed.
"""
import argparse
import asyncio
import json
import os
import time
import uuid
from pathlib import Path

from mcp import ClientSession, StdioServerParameters
from mcp.client.stdio import stdio_client
from jobs import TERMINAL
from policy import ROOT, LINEAGE, configure_environment, diagnostic_path

configure_environment()


async def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--edit', action='store_true')
    parser.add_argument('--save-reopen', action='store_true')
    parser.add_argument('--reject-only', action='store_true',help='Test stale/wrong-document refusal without changing any source property')
    opts = parser.parse_args()
    run_id = uuid.uuid4().hex
    out = diagnostic_path('live-test') / run_id
    out.mkdir(parents=True)
    print(json.dumps({'evidence': str(out)}), flush=True)
    # Read the same project configuration Codex resolves, not a second launch spec.
    import tomllib
    cfg = tomllib.loads((ROOT / '.codex/config.toml').read_text())['mcp_servers']['fusion-reliable']
    params = StdioServerParameters(command=cfg['command'], args=cfg['args'],
                                  cwd=cfg['cwd'], env=dict(os.environ, **cfg.get('env', {})))
    counter = 0
    async with stdio_client(params) as (reader, writer):
        async with ClientSession(reader, writer) as client:
            init = await client.initialize()
            (out / 'initialize.json').write_text(init.model_dump_json(indent=2))

            async def call(name, args, expect_error=False):
                nonlocal counter
                counter += 1
                stem = out / f'{counter:03d}-{name}'
                stem.with_suffix('.request.json').write_text(json.dumps(args, indent=2))
                reply = await client.call_tool(name, args)
                stem.with_suffix('.response.json').write_text(reply.model_dump_json(indent=2))
                if expect_error:
                    assert reply.isError, f'{name} unexpectedly accepted invalid input'
                    return reply
                if reply.isError:
                    raise RuntimeError(str(reply.content))
                return reply.structuredContent or json.loads(reply.content[0].text)

            async def job(name, args):
                result = await call(name, args)
                deadline = time.monotonic() + 240
                while result['status'] not in TERMINAL:
                    if time.monotonic() > deadline:
                        raise TimeoutError(f"Poll existing operation {args['operation_id']}; do not replay with a new ID")
                    await asyncio.sleep(1)
                    result = await call('fusion_get_job', {'operation_id': args['operation_id']})
                print(json.dumps({'operation': args['operation_id'], 'status': result['status'],
                                  'error': result.get('error')}), flush=True)
                return result

            session = await call('fusion_get_session', {})
            print(json.dumps(session, indent=2), flush=True)
            assert session['lineage'] == LINEAGE
            base = await call('fusion_verify_assembly', {'lineage': LINEAGE, 'expected_state': session['state']})
            assert base['matches_expected']
            (out / 'baseline.json').write_text(json.dumps(base, indent=2))
            await call('fusion_inspect_assembly', {'lineage': LINEAGE, 'limit': 10})
            await call('fusion_inspect_entity', {'lineage': LINEAGE, 'root_component': True})
            if opts.edit or opts.reject_only:
                attr = {'root_component': True, 'group': 'ArmothyMCPQualification', 'name': run_id}
                add = dict(lineage=LINEAGE, expected_state=session['state'], operation_id=run_id + '_add',
                           changes=[dict(attr, kind='set_attribute', value='reversible live test')])
                for label, fields, error in [('wrong_document', {'lineage': 'wrong-lineage'}, 'WRONG_DOCUMENT'),
                                              ('stale_state', {'expected_state': 'stale'}, 'STALE_STATE')]:
                    reject = dict(add, **fields)
                    reject['operation_id'] = run_id + '_' + label
                    result = await job('fusion_apply_changes', reject)
                    assert result['status'] == 'failed_before_mutation' and error in result['error']
            if opts.edit:
                # Persist cleanup intent before the first edit. A failed or interrupted
                # test can be recovered from this record without guessing the attribute.
                (out / 'cleanup.json').write_text(json.dumps(dict(lineage=LINEAGE,
                    operation_id=run_id + '_remove', changes=[dict(attr, kind='delete_attribute')]), indent=2))
                result = await job('fusion_apply_changes', add)
                assert result['status'] == 'applied_verified', result
                try:
                    duplicate = await call('fusion_apply_changes', add)
                    assert duplicate == result, 'Duplicate request changed its terminal ledger record'
                    conflict = dict(add, changes=[dict(attr, kind='set_attribute', value='conflict')])
                    reply = await call('fusion_apply_changes', conflict, expect_error=True)
                    assert 'OPERATION_ID_CONFLICT' in str(reply.content)
                    edited = await call('fusion_inspect_entity', {'lineage': LINEAGE, 'root_component': True})
                    assert [attr['group'], run_id, 'reversible live test'] in edited['attributes']
                finally:
                    current = await call('fusion_get_session', {})
                    cleanup = json.loads((out / 'cleanup.json').read_text())
                    cleanup['expected_state'] = current['state']
                    result = await job('fusion_apply_changes', cleanup)
                    assert result['status'] == 'applied_verified', result
            final = await call('fusion_verify_assembly', {'lineage': LINEAGE, 'expected_state': base['state']})
            (out / 'after.json').write_text(json.dumps(final, indent=2))
            assert final['matches_expected'], 'Assembly differs from baseline; inspect before continuing'
            if opts.save_reopen:
                result = await job('fusion_save_and_verify', dict(lineage=LINEAGE, expected_state=base['state'],
                    operation_id=run_id + '_reopen', description='Repo MCP reversible qualification; assembly unchanged'))
                assert result['status'] == 'saved_reopened', result
                final = await call('fusion_verify_assembly', {'lineage': LINEAGE, 'expected_state': base['state']})
                assert final['matches_expected']
                (out / 'reopened.json').write_text(json.dumps(final, indent=2))
            result = {'passed': True, 'lineage': LINEAGE, 'state': base['state'],
                      'reversible_edit': opts.edit, 'save_reopen': opts.save_reopen,
                      'rejection_tests':opts.edit or opts.reject_only,
                      'assembly_signature_preserved': True, 'evidence': str(out)}
            (out / 'result.json').write_text(json.dumps(result, indent=2))
            print(json.dumps(result, indent=2), flush=True)


if __name__ == '__main__':
    asyncio.run(main())
