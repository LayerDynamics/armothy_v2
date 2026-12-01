"""Install the runtime and project configuration inside the checkout only."""
import argparse, json, os, subprocess, sys, venv, tomllib
from pathlib import Path
sys.dont_write_bytecode = True
from policy import ROOT, configure_environment, runtime_path
from connection import validate_local_endpoint

def configure_project(python):
    config = ROOT / '.codex/config.toml'
    config.parent.mkdir(exist_ok=True)
    begin, end = '# BEGIN ARMOTHY MANAGED CONFIG', '# END ARMOTHY MANAGED CONFIG'
    existing = config.read_text() if config.exists() else ''
    previous = tomllib.loads(existing).get('mcp_servers', {}).get('fusion-reliable', {}).get('env', {})
    endpoint = os.environ.get('FUSION_MCP_URL', previous.get('FUSION_MCP_URL', 'http://127.0.0.1:27182/mcp'))
    validate_local_endpoint(endpoint)
    if begin in existing:
        a = existing.index(begin)
        b = existing.index(end, a) + len(end)
        existing = existing[:a] + existing[b:]
    elif any(x in existing for x in ('[mcp_servers.fusion-reliable]', '[mcp_servers.fusion-native]', '[shell_environment_policy.set]', '[sandbox_workspace_write]')):
        raise RuntimeError('Project configuration requires an explicit merge; refusing to overwrite it.')
    q = json.dumps
    block = f'''{begin}
sandbox_mode = "workspace-write"

[sandbox_workspace_write]
exclude_tmpdir_env_var = true
exclude_slash_tmp = true

[shell_environment_policy.set]
TMPDIR = {q(str(runtime_path('tmp')))}
TEMP = {q(str(runtime_path('tmp')))}
TMP = {q(str(runtime_path('tmp')))}
TMPPREFIX = {q(str(runtime_path('tmp/zsh')))}
PYTHONDONTWRITEBYTECODE = "1"

# The raw server is an internal transport, not an unguarded agent tool.
[mcp_servers.fusion-native]
enabled = false

[mcp_servers.fusion-reliable]
command = {q(str(python))}
args = ["-B", {q(str(ROOT/'plugins/armothy/server.py'))}]
cwd = {q(str(ROOT))}
enabled = true
startup_timeout_sec = 20
tool_timeout_sec = 240

[mcp_servers.fusion-reliable.env]
FUSION_MCP_URL = {q(endpoint)}
PYTHONDONTWRITEBYTECODE = "1"
TMPDIR = {q(str(runtime_path('tmp')))}
{end}
'''
    config.write_text(block + '\n' + existing.strip() + '\n')
    definition = {'matcher': '*', 'hooks': [{'type': 'command', 'command': 'python3 -B ' + q(str(ROOT/'plugins/armothy/hooks/repo_guard.py')), 'timeout': 10, 'statusMessage': 'Enforcing Armothy repository paths'}]}
    hook_path = ROOT / '.codex/hooks.json'
    hook = json.loads(hook_path.read_text()) if hook_path.exists() else {'hooks': {}}
    groups = hook.setdefault('hooks', {}).setdefault('PreToolUse', [])
    groups[:] = [g for g in groups if not any('plugins/armothy/hooks/repo_guard.py' in h.get('command', '') for h in g.get('hooks', []))]
    groups.append(definition)
    hook_path.write_text(json.dumps(hook, indent=2) + '\n')
    d = ROOT / '.agents/plugins'
    d.mkdir(parents=True, exist_ok=True)
    market = {'name': 'armothy-repo', 'interface': {'displayName': 'Armothy engineering tools'}, 'plugins': [{'name': 'armothy', 'source': {'source': 'local', 'path': './plugins/armothy'}, 'policy': {'installation': 'AVAILABLE', 'authentication': 'ON_INSTALL'}, 'category': 'Productivity'}]}
    path = d / 'marketplace.json'
    if path.exists() and json.loads(path.read_text()) != market:
        raise RuntimeError('Existing marketplace differs; merge explicitly.')
    path.write_text(json.dumps(market, indent=2) + '\n')
    d = ROOT / '.agents/skills'
    d.mkdir(parents=True, exist_ok=True)
    link = d / 'armothy-fusion'
    if not link.exists():
        link.symlink_to('../../plugins/armothy/skills/armothy-fusion', target_is_directory=True)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--toolkit',choices=['plan','install','dependencies','verify','uninstall'])
    args=parser.parse_args()
    if sys.version_info < (3, 11):
        raise SystemExit('Python 3.11+ required; Python 3.12 is the tested runtime.')
    configure_environment()
    if args.toolkit:
        subprocess.run([sys.executable,'-B',str(ROOT/'plugins/armothy/toolkit_install.py'),args.toolkit],check=True,cwd=ROOT)
        return
    runtime = runtime_path('venv')
    if not (runtime/'bin/python').exists():
        venv.EnvBuilder(with_pip=True).create(runtime)
    python = runtime/'bin/python'
    subprocess.run([str(python), '-B', '-m', 'pip', 'install', '--cache-dir', str(runtime_path('pip-cache')), '-r', str(ROOT/'plugins/armothy/requirements.lock')], check=True, cwd=ROOT)
    configure_project(python)
    runtime_path('installation.json').write_text(json.dumps({'repo': str(ROOT), 'python': str(python), 'source': str(ROOT/'plugins/armothy/server.py')}, indent=2))
    print('Repo-local runtime, skill discovery, plugin catalog and Codex configuration installed.')

if __name__ == '__main__':
    main()
