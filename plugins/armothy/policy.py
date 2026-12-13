"""Armothy-controlled output boundary. Fusion/host application storage is separate."""
import os,sys,tempfile
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
if not (ROOT/'AGENTS.md').is_file() or not (ROOT/'CAD').is_dir():
    # A host may cache the plugin. Resolve the actual checkout, then launch its source.
    candidates=[Path.cwd().resolve(),*Path.cwd().resolve().parents]
    ROOT=next((p for p in candidates if (p/'AGENTS.md').is_file() and (p/'CAD').is_dir() and (p/'plugins/armothy').is_dir()),None)
    if ROOT is None:raise RuntimeError('Run Armothy tooling from its checkout; no repository root was found.')
LINEAGE='urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA'
LEGACY_LINEAGE='urn:adsk.wipprod:dm.lineage:xcXe9Jv2QoW8wvwPsPKo2A'
DIAGNOSTIC_ROOT=Path(os.environ['ARMOTHY_DIAGNOSTIC_ROOT']).expanduser() if os.environ.get('ARMOTHY_DIAGNOSTIC_ROOT') else (Path.home()/'.codex/artifacts/armothy/geometry-toolkit')

def diagnostic_path(relative=''):
    """Host-owned diagnostic destination, overridable via ARMOTHY_DIAGNOSTIC_ROOT."""
    base=Path(os.environ['ARMOTHY_DIAGNOSTIC_ROOT']).expanduser() if os.environ.get('ARMOTHY_DIAGNOSTIC_ROOT') else DIAGNOSTIC_ROOT
    root=base.resolve()
    if root!=base.absolute():raise ValueError('Diagnostic root must not redirect through a symlink')
    p=(root/relative).resolve()
    if not p.is_relative_to(root):raise ValueError('Diagnostic path escapes fixed evidence root')
    return p
def preferred_python312():
    """Return the canonical Python 3.12 interpreter for all repo virtualenvs."""
    for candidate in (
        Path('/opt/homebrew/bin/python3.12'),
        Path('/opt/homebrew/opt/python@3.12/bin/python3.12'),
        Path('/usr/local/bin/python3.12'),
        Path(sys._base_executable),
    ):
        if candidate.exists():
            resolved=candidate.resolve()
            if resolved.is_file():
                return resolved
    return Path(sys.executable).resolve()
def within_repo(path):
    p=Path(path).expanduser()
    if not p.is_absolute():p=ROOT/p
    p=p.resolve()
    try:p.relative_to(ROOT)
    except ValueError:raise ValueError('REPO_ONLY: path escapes Armothy checkout: '+str(p))
    return p
def runtime_path(relative=''):
    return within_repo(ROOT/'.armothy-runtime'/relative)
def configure_environment():
    tmp=runtime_path('tmp');tmp.mkdir(parents=True,exist_ok=True)
    for k in ['TMPDIR','TEMP','TMP']:os.environ[k]=str(tmp)
    os.environ['TMPPREFIX']=str(tmp/'zsh')
    os.environ['PIP_NO_CACHE_DIR']='1'
    os.environ.pop('PIP_CACHE_DIR',None)
    os.environ['XDG_CACHE_HOME']=str(runtime_path('cache'))
    os.environ['PYTHONDONTWRITEBYTECODE']='1';sys.dont_write_bytecode=True;tempfile.tempdir=str(tmp)
    return tmp


def configure_native_environment():
    """Do not redirect an already-running Fusion process's own save/cache IO.

    Native handlers use explicit bounded destinations. CLI children still use
    configure_environment(). Undo only values previously installed by Armothy;
    preserve unrelated host settings.
    """
    import subprocess
    owned={'TMPDIR':str(runtime_path('tmp')),'TEMP':str(runtime_path('tmp')),
           'TMP':str(runtime_path('tmp')),'TMPPREFIX':str(runtime_path('tmp/zsh')),
           'PIP_NO_CACHE_DIR':'1','XDG_CACHE_HOME':str(runtime_path('cache'))}
    for key,value in owned.items():
        if os.environ.get(key)!=value:continue
        if key=='TMPDIR' and sys.platform=='darwin':
            result=subprocess.run(['/usr/bin/getconf','DARWIN_USER_TEMP_DIR'],capture_output=True,text=True,check=True)
            host_temp=Path(result.stdout.strip())
            if not host_temp.is_absolute() or not host_temp.is_dir():raise RuntimeError('Invalid macOS application temporary directory')
            os.environ[key]=str(host_temp)+'/'
        else:os.environ.pop(key,None)
    if tempfile.tempdir==owned['TMPDIR']:tempfile.tempdir=None
    sys.dont_write_bytecode=True
