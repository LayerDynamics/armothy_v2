"""Install the runtime, konnect binary, and project configuration inside the checkout only."""
import argparse, hashlib, json, os, shutil, subprocess, sys, time, tomllib
from pathlib import Path

sys.dont_write_bytecode = True
from policy import ROOT, configure_environment, preferred_python312, runtime_path
from connection import validate_local_endpoint

RUNTIME_LOCK = ROOT / 'requirements-runtime.lock'
MCP_LOCK = ROOT / 'plugins/armothy/requirements.lock'
KICAD_CLI_DEFAULT = Path('/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli')


def _sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _konnect_version(binary: Path) -> str | None:
    if not binary.is_file():
        return None
    try:
        out = subprocess.check_output([str(binary), '--version'], text=True, stderr=subprocess.STDOUT, timeout=10)
        return out.strip()
    except Exception:
        return None


def provision_konnect() -> dict:
    """Ensure .armothy-runtime/bin/konnect is present and executable."""
    target = runtime_path('bin') / 'konnect'
    target.parent.mkdir(parents=True, exist_ok=True)
    source = 'existing'
    if not target.is_file():
        kicad_candidates = [
            Path.home() / 'Documents/KiCad/10.0/3rdparty/plugins/com_github_mixelpixx_konnect/bin/konnect',
            Path.home() / 'Documents/KiCad/9.0/3rdparty/plugins/com_github_mixelpixx_konnect/bin/konnect',
        ]
        for candidate in kicad_candidates:
            try:
                if candidate.is_file():
                    shutil.copy2(candidate, target)
                    target.chmod(0o755)
                    source = str(candidate)
                    break
            except OSError:
                continue
    if not target.is_file():
        rust_src = ROOT / 'tools/pcb/Konnect'
        if (rust_src / 'Cargo.toml').is_file() and shutil.which('cargo'):
            subprocess.run(['cargo', 'build', '--release'], cwd=rust_src, check=True)
            built = rust_src / 'target/release/konnect'
            if built.is_file():
                shutil.copy2(built, target)
                target.chmod(0o755)
                source = 'cargo-build'
    version = _konnect_version(target)
    return {
        'path': str(target),
        'installed': target.is_file() and version is not None,
        'version': version,
        'source': source if target.is_file() else 'missing',
    }


def _strip_block(text: str, begin: str, end: str) -> str:
    if begin in text:
        a = text.index(begin)
        b = text.index(end, a) + len(end)
        text = text[:a] + text[b:]
    return text


def _runtime_env_dict(endpoint: str) -> dict[str, str]:
    tmp = str(runtime_path('tmp'))
    return {
        'FUSION_MCP_URL': endpoint,
        'PYTHONDONTWRITEBYTECODE': '1',
        'TMPDIR': tmp,
        'TEMP': tmp,
        'TMP': tmp,
        'TMPPREFIX': str(runtime_path('tmp/zsh')),
    }


def configure_project(python: Path, konnect_info: dict | None = None):
    config = ROOT / '.codex/config.toml'
    config.parent.mkdir(exist_ok=True)
    begin, end = '# BEGIN ARMOTHY MANAGED CONFIG', '# END ARMOTHY MANAGED CONFIG'
    pcb_begin, pcb_end = '# BEGIN ARMOTHY PCB CONFIG', '# END ARMOTHY PCB CONFIG'
    existing = config.read_text() if config.exists() else ''
    parsed = tomllib.loads(existing) if existing.strip() else {}
    previous = parsed.get('mcp_servers', {}).get('fusion-reliable', {}).get('env', {})
    endpoint = os.environ.get('FUSION_MCP_URL', previous.get('FUSION_MCP_URL', 'http://127.0.0.1:27182/mcp'))
    validate_local_endpoint(endpoint)

    if begin in existing:
        existing = _strip_block(existing, begin, end)
    elif any(
        x in existing
        for x in (
            '[mcp_servers.fusion-reliable]',
            '[mcp_servers.fusion-native]',
            '[shell_environment_policy.set]',
            '[sandbox_workspace_write]',
        )
    ):
        raise RuntimeError('Project configuration requires an explicit merge; refusing to overwrite it.')

    if pcb_begin in existing:
        existing = _strip_block(existing, pcb_begin, pcb_end)

    # If konnect/kicad-mcp were previously placed inside the toolkit block, strip the stale toolkit block
    # when stltosolid is not installed so toolkit_install.py never overwrites PCB MCP servers.
    tk_begin, tk_end = '# BEGIN ARMOTHY TOOLKIT CONFIG', '# END ARMOTHY TOOLKIT CONFIG'
    stltosolid_py = runtime_path('toolkit/environments/stltosolid') / 'bin/python'
    if tk_begin in existing:
        a = existing.index(tk_begin)
        b = existing.index(tk_end, a) + len(tk_end)
        tk_slice = existing[a:b]
        if '[mcp_servers.konnect]' in tk_slice or '[mcp_servers.kicad-mcp]' in tk_slice or not stltosolid_py.is_file():
            existing = existing[:a] + existing[b:]

    q = json.dumps
    tmp = str(runtime_path('tmp'))
    tmpprefix = str(runtime_path('tmp/zsh'))
    managed_block = f'''{begin}
sandbox_mode = "workspace-write"

[sandbox_workspace_write]
exclude_tmpdir_env_var = true
exclude_slash_tmp = true

[shell_environment_policy.set]
TMPDIR = {q(tmp)}
TEMP = {q(tmp)}
TMP = {q(tmp)}
TMPPREFIX = {q(tmpprefix)}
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
TMPDIR = {q(tmp)}
TEMP = {q(tmp)}
TMP = {q(tmp)}
TMPPREFIX = {q(tmpprefix)}
{end}'''

    konnect_bin = Path(konnect_info['path']) if konnect_info else (runtime_path('bin') / 'konnect')
    konnect_cfg = Path.home() / 'Library/Application Support/konnect/config.toml'
    codex_konnect_args = ['--client', 'codex', '--config', str(konnect_cfg)]
    gemini_konnect_args = ['--config', str(konnect_cfg)]
    kicad_mcp_dir = ROOT / 'tools/pcb/KiCAD-MCP-Server'
    kicad_mcp_entry = kicad_mcp_dir / 'dist/index.js'

    pcb_block = f'''{pcb_begin}
[mcp_servers.konnect]
command = {q(str(konnect_bin))}
args = {q(codex_konnect_args)}
cwd = {q(str(ROOT))}
enabled = true
startup_timeout_sec = 20
tool_timeout_sec = 120

[mcp_servers.kicad-mcp]
command = "node"
args = [{q(str(kicad_mcp_entry))}]
cwd = {q(str(kicad_mcp_dir))}
enabled = true
startup_timeout_sec = 20
tool_timeout_sec = 120

[mcp_servers.kicad-mcp.env]
KICAD_CLI_PATH = {q(str(KICAD_CLI_DEFAULT))}
{pcb_end}'''

    parts = [managed_block, pcb_block]
    remainder = existing.strip()
    if remainder:
        parts.append(remainder)
    config.write_text('\n\n'.join(parts) + '\n')

    # Generate aligned .gemini/settings.json from the same resolved paths.
    gemini_path = ROOT / '.gemini/settings.json'
    gemini_path.parent.mkdir(parents=True, exist_ok=True)
    gemini_doc = json.loads(gemini_path.read_text()) if gemini_path.is_file() else {}
    mcp_servers = {
        'fusion-reliable': {
            'command': str(python),
            'args': ['-B', str(ROOT / 'plugins/armothy/server.py')],
            'cwd': str(ROOT),
            'env': _runtime_env_dict(endpoint),
            'timeout': 240000,
        },
        'konnect': {
            'command': str(konnect_bin),
            'args': gemini_konnect_args,
            'cwd': str(ROOT),
            'timeout': 120000,
        },
        'kicad-mcp': {
            'command': 'node',
            'args': [str(kicad_mcp_entry)],
            'cwd': str(kicad_mcp_dir),
            'env': {
                'KICAD_CLI_PATH': str(KICAD_CLI_DEFAULT),
            },
            'timeout': 120000,
        },
    }
    if stltosolid_py.is_file():
        mcp_servers['stltosolid'] = {
            'command': str(python),
            'args': ['-B', str(ROOT / 'plugins/armothy/stltosolid_launch.py')],
            'cwd': str(ROOT),
            'timeout': 300000,
        }
    gemini_doc['mcpServers'] = mcp_servers
    gemini_path.write_text(json.dumps(gemini_doc, indent=2) + '\n')

    definition = {
        'matcher': '*',
        'hooks': [
            {
                'type': 'command',
                'command': 'python3 -B ' + q(str(ROOT / 'plugins/armothy/hooks/repo_guard.py')),
                'timeout': 10,
                'statusMessage': 'Enforcing Armothy repository paths',
            }
        ],
    }
    hook_path = ROOT / '.codex/hooks.json'
    hook = json.loads(hook_path.read_text()) if hook_path.exists() else {'hooks': {}}
    groups = hook.setdefault('hooks', {}).setdefault('PreToolUse', [])
    groups[:] = [
        g
        for g in groups
        if not any('plugins/armothy/hooks/repo_guard.py' in h.get('command', '') for h in g.get('hooks', []))
    ]
    groups.append(definition)
    hook_path.write_text(json.dumps(hook, indent=2) + '\n')

    d = ROOT / '.agents/plugins'
    d.mkdir(parents=True, exist_ok=True)
    market = {
        'name': 'armothy-repo',
        'interface': {'displayName': 'Armothy engineering tools'},
        'plugins': [
            {
                'name': 'armothy',
                'source': {'source': 'local', 'path': './plugins/armothy'},
                'policy': {'installation': 'AVAILABLE', 'authentication': 'ON_INSTALL'},
                'category': 'Productivity',
            }
        ],
    }
    path = d / 'marketplace.json'
    if path.exists() and json.loads(path.read_text()) != market:
        raise RuntimeError('Existing marketplace differs; merge explicitly.')
    path.write_text(json.dumps(market, indent=2) + '\n')

    d = ROOT / '.agents/skills'
    d.mkdir(parents=True, exist_ok=True)
    link = d / 'armothy-fusion'
    if not link.exists():
        link.symlink_to('../../plugins/armothy/skills/armothy-fusion', target_is_directory=True)


def write_installation_manifest(python: Path, base_python: Path, lockfile: Path, groups: list[str], konnect_info: dict):
    py_ver = subprocess.check_output([str(python), '-B', '-c', 'import platform; print(platform.python_version())'], text=True).strip()
    pyvenv_cfg = (runtime_path('venv') / 'pyvenv.cfg').read_text() if (runtime_path('venv') / 'pyvenv.cfg').is_file() else ''
    venv_mode = 'copies' if '--copies' in pyvenv_cfg else 'symlinks'
    manifest = {
        'repo': str(ROOT),
        'python': str(python),
        'python_version': py_ver,
        'base_python': str(base_python),
        'venv_mode': venv_mode,
        'source': str(ROOT / 'plugins/armothy/server.py'),
        'lockfile': str(lockfile.relative_to(ROOT)),
        'lockfile_sha256': _sha256_file(lockfile),
        'groups': groups,
        'konnect': konnect_info,
        'installed_at': time.strftime('%Y-%m-%dT%H:%M:%SZ', time.gmtime()),
    }
    runtime_path('installation.json').write_text(json.dumps(manifest, indent=2) + '\n')
    return manifest


def run_doctor() -> int:
    issues: list[str] = []
    manifest_path = runtime_path('installation.json')
    manifest = json.loads(manifest_path.read_text()) if manifest_path.is_file() else None
    if manifest is None:
        issues.append('Missing .armothy-runtime/installation.json; run python3.12 plugins/armothy/install.py')

    python = runtime_path('venv') / 'bin/python'
    if not python.is_file():
        issues.append('Missing .armothy-runtime/venv/bin/python')
    else:
        py_ver = subprocess.check_output([str(python), '-B', '-c', 'import platform; print(platform.python_version())'], text=True).strip()
        if manifest and manifest.get('python_version') and manifest['python_version'] != py_ver:
            issues.append(f"Python version drift: manifest={manifest['python_version']} actual={py_ver}")
        check = subprocess.run([str(python), '-B', '-m', 'pip', 'check'], capture_output=True, text=True, cwd=ROOT)
        if check.returncode != 0:
            issues.append('pip check failed: ' + (check.stdout + check.stderr).strip())

    lockfile = RUNTIME_LOCK if RUNTIME_LOCK.is_file() else MCP_LOCK
    if manifest:
        expected_lock = manifest.get('lockfile')
        actual_sha = _sha256_file(lockfile)
        if expected_lock and (ROOT / expected_lock).is_file():
            actual_sha = _sha256_file(ROOT / expected_lock)
        if manifest.get('lockfile_sha256') != actual_sha:
            issues.append(f"Lockfile SHA-256 drift ({lockfile.name}): reinstall via plugins/armothy/install.py")

    konnect_bin = runtime_path('bin') / 'konnect'
    konnect_ver = _konnect_version(konnect_bin)
    if not konnect_ver:
        issues.append('Missing or non-executable .armothy-runtime/bin/konnect')

    for cfg_rel in ('.codex/config.toml', '.gemini/settings.json'):
        cfg_path = ROOT / cfg_rel
        if not cfg_path.is_file():
            issues.append(f'Missing {cfg_rel}')
            continue
        try:
            if cfg_path.suffix == '.toml':
                tomllib.loads(cfg_path.read_text())
            else:
                json.loads(cfg_path.read_text())
        except Exception as e:
            issues.append(f'Invalid {cfg_rel}: {e}')

    report = {
        'ok': not issues,
        'issues': issues,
        'manifest': manifest,
        'konnect_version': konnect_ver,
    }
    print(json.dumps(report, indent=2))
    return 0 if not issues else 1


def main():
    parser = argparse.ArgumentParser(description='Install Armothy repo-local runtime and client MCP configs.')
    parser.add_argument('--toolkit', choices=['plan', 'install', 'dependencies', 'verify', 'uninstall'])
    parser.add_argument('--toolkit-names', nargs='*', help='Optional toolkit names passed to toolkit_install.py --names')
    parser.add_argument('--mcp-only', action='store_true', help='Install minimal MCP-only lockfile instead of full requirements-runtime.lock')
    parser.add_argument('--config-only', action='store_true', help='Skip pip install; refresh konnect, client configs, and installation.json')
    parser.add_argument('--doctor', '--verify', dest='doctor', action='store_true', help='Check installation.json, lockfile hash, venv health, and konnect')
    args = parser.parse_args()
    if sys.version_info < (3, 11):
        raise SystemExit('Python 3.11+ required; Python 3.12 is the tested runtime.')
    configure_environment()
    if args.doctor:
        raise SystemExit(run_doctor())
    if args.toolkit:
        cmd = [str(preferred_python312()), '-B', str(ROOT / 'plugins/armothy/toolkit_install.py'), args.toolkit]
        if args.toolkit_names:
            cmd += ['--names', *args.toolkit_names]
        subprocess.run(cmd, check=True, cwd=ROOT)
        return

    base_python = preferred_python312()
    runtime = runtime_path('venv')
    if not (runtime / 'bin/python').exists():
        subprocess.run([str(base_python), '-B', '-m', 'venv', '--symlinks', str(runtime)], check=True, cwd=ROOT)
    python = runtime / 'bin/python'
    lockfile = MCP_LOCK if (args.mcp_only or not RUNTIME_LOCK.is_file()) else RUNTIME_LOCK
    groups = ['mcp'] if lockfile == MCP_LOCK else ['mcp', 'control', 'sim', 'learning', 'pcb', 'dev']

    if not args.config_only:
        subprocess.run(
            [str(python), '-B', '-m', 'pip', 'install', '--no-cache-dir', '-r', str(lockfile)],
            check=True,
            cwd=ROOT,
        )

    konnect_info = provision_konnect()
    configure_project(python, konnect_info=konnect_info)
    write_installation_manifest(python, base_python, lockfile, groups, konnect_info)
    print('Repo-local runtime, konnect, skill discovery, plugin catalog, Codex & Gemini configurations installed.')


if __name__ == '__main__':
    main()
