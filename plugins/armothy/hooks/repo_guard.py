"""Project PreToolUse hook: confine shell writes and reject escaping edit paths.

Host hook trust is required. Typed MCP path guards operate independently.
"""
import json,re,shlex,sys
from pathlib import Path
sys.dont_write_bytecode=True
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from policy import ROOT,within_repo

def evaluate(event):
    name=event.get('tool_name','');data=event.get('tool_input',{})
    def deny(reason):return {'hookSpecificOutput':{'hookEventName':'PreToolUse','permissionDecision':'deny','permissionDecisionReason':reason}}
    if 'fusion-native' in name or 'fusion_mcp_execute' in name or 'fusion_execute_script' in name:
        return deny('Use the repo-owned typed Fusion MCP. Unrestricted script execution bypasses the repo-only boundary.')
    if name in ('Bash','exec_command','functions.exec_command'):
        key='command' if 'command' in data else 'cmd';command=data.get(key)
        if not isinstance(command,str):return deny('Missing shell command')
        runner=ROOT/'plugins/armothy/repo_run.py'
        # Always wrap, including nested runner invocations: no string-based bypass.
        wrapped='python3 -B '+shlex.quote(str(runner))+' --shell '+shlex.quote(command)
        updated=dict(data);updated[key]=wrapped
        if 'workdir' in updated:updated['workdir']=str(ROOT)
        return {'hookSpecificOutput':{'hookEventName':'PreToolUse','permissionDecision':'allow','updatedInput':updated}}
    if name in ('apply_patch','Edit','Write'):
        patch=data.get('command',data.get('patch',data.get('input','')))
        paths=re.findall(r'^\*\*\* (?:Add File|Update File|Delete File|Move to): (.+)$',patch,re.M)
        if 'file_path' in data:paths.append(data['file_path'])
        try:
            for path in paths:within_repo(Path(event.get('cwd',str(ROOT)))/path)
        except ValueError as e:return deny(str(e))
    if isinstance(data,dict) and any(w in name.lower() for w in ('write','export','save_file','create_file')):
        try:
            for k in ('path','file_path','output_path','destination'):
                if k in data and isinstance(data[k],str):within_repo(data[k])
        except ValueError as e:return deny(str(e))
    return {}
if __name__=='__main__':
    try:print(json.dumps(evaluate(json.load(sys.stdin))))
    except Exception as e:
        print(json.dumps({'hookSpecificOutput':{'hookEventName':'PreToolUse','permissionDecision':'deny','permissionDecisionReason':'Repository guard could not validate this call: '+str(e)}}))
