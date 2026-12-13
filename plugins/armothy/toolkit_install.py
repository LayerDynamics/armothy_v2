"""Reproducible toolkit staging, narrow Fusion registration, and dependencies.

Upstream checkouts are never edited. Compatibility adaptations are applied to
managed application copies. The external registration transaction has backups
and a hash-checked uninstall; unrelated installations are preserved.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import uuid
import venv
import xml.etree.ElementTree as ET

from policy import ROOT,configure_environment,preferred_python312,runtime_path,within_repo,diagnostic_path
from toolkit_inventory import REPOSITORIES,native_entries,registration_plan,active_app

STATE=diagnostic_path('installation/state.json')

def hash_file(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def source_revision(repository):
    folder=ROOT/'tools'/repository
    revision=subprocess.check_output(['git','-C',str(folder),'rev-parse','HEAD'],text=True).strip()
    dirty=subprocess.check_output(['git','-C',str(folder),'status','--porcelain'],text=True)
    diff=subprocess.check_output(['git','-C',str(folder),'diff','--binary','HEAD'])
    return {'revision':revision,'dirty_status':dirty.splitlines(),
            'tracked_diff_sha256':hashlib.sha256(diff).hexdigest()}

def copy_tree(source,destination):
    source=within_repo(source);destination=within_repo(destination)
    for path in source.rglob('*'):
        if path.is_symlink() and not path.resolve().is_relative_to(ROOT):raise ValueError('External source symlink: '+str(path))
    shutil.copytree(source,destination,dirs_exist_ok=True,
        ignore=shutil.ignore_patterns('.git','__pycache__','*.pyc','node_modules','.venv','*.egg-info'))

def replace_required(path,old,new):
    text=path.read_text()
    if old not in text:raise RuntimeError('Upstream adaptation no longer matches '+str(path))
    path.write_text(text.replace(old,new))

def stage_native():
    rows=[]
    previous=json.loads(STATE.read_text()) if STATE.is_file() else {}
    known={e['name']:e for e in previous.get('native_entries',[])}
    run=uuid.uuid4().hex
    for entry in native_entries():
        stage=Path(entry['stage']);source=Path(entry['source'])
        # Keep generated comparisons/configuration and unrelated runtime files.
        # Back up source conflicts before replacing managed package files.
        backups=[];expected=known.get(entry['name'],{}).get('installed_sources',{})
        if stage.exists():
            for path in source.rglob('*'):
                if not path.is_file() or path.suffix not in ('.py','.manifest'):continue
                relative=path.relative_to(source)
                if any(part in ('.git','__pycache__','.venv','node_modules') for part in relative.parts):continue
                target=within_repo(stage/relative)
                if target.is_file() and hash_file(target)!=expected.get(str(relative)):
                    backup=diagnostic_path('installation/source-conflicts/'+run+'/'+entry['name']+'/'+str(relative))
                    backup.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(target,backup)
                    backups.append({'file':str(target),'backup':str(backup),'sha256':hash_file(backup)})
        copy_tree(source,stage)
        # Read the authoritative upstream basename. A repeat ROS2 install also
        # has our renamed manifest, which must not be mistaken for a second
        # upstream entry point.
        manifests=[stage/p.name for p in source.glob('*.manifest')]
        if len(manifests)!=1:raise ValueError('Expected one manifest for '+entry['name'])
        manifest=json.loads(manifests[0].read_text())
        manifest.update(type=entry['kind'],runOnStartup=False)
        # Upstream ROS2 has a mismatched manifest/entrypoint basename.
        target=stage/(entry['name']+'.manifest')
        if manifests[0]!=target:manifests[0].unlink()
        manifest['id']=str(uuid.uuid5(uuid.NAMESPACE_URL,'armothy:'+entry['repository']+':'+entry['name']))
        target.write_text(json.dumps(manifest,indent=2))
        if not (stage/(entry['name']+'.py')).is_file():raise ValueError('Missing entry point for '+entry['name'])
        if entry['name']=='Fusion360DevTools':
            p=stage/'commands/performance/report.py'
            replace_required(p,"CAPTURE_DIR = os.path.join(os.path.expanduser('~'), os.path.basename(ADDIN_DIR), 'PERFORMANCE')",
                'CAPTURE_DIR = '+repr(str(diagnostic_path('Fusion360DevTools/PERFORMANCE'))))
        if entry['name']=='ChangeComparer_Python':
            # This add-in writes comparison images beside its maintained runtime
            # copy, rather than modifying the submodule checkout.
            pass
        if entry['repository']=='fusion2urdf-ros2':
            replace_required(stage/'utils/utils.py',
                'from distutils.dir_util import copy_tree',
                'from shutil import copytree\ndef copy_tree(source, destination):\n    return copytree(source, destination, dirs_exist_ok=True)')
        if entry['repository']=='Fusion360-Scripts' and entry['name']!='Print-Camera-State':
            path=stage/(entry['name']+'.py')
            text=path.read_text().replace('self._filename = dataFile.name',
                "self._filename = dataFile.name if dataFile else 'UnsavedDesign'")
            text=text.replace('os.path.expanduser("~/Desktop/")',repr(str(diagnostic_path('animations'))+'/'))
            if entry['name']=='Spin-Animation':
                # Fusion command lengths and camera extents both use cm.
                # Upstream divided this default by 2.54 but never converted
                # it back in collectFrames, clipping an initially fitted view.
                text=text.replace('camera.viewExtents / 2.54','camera.viewExtents')
            if entry['name']=='Design-Version-Timelapse':
                text=text.replace('import neu_server','').replace('import neu_modeling','')
                text=text.replace('self._turnOffSectionAnalysis = True','self._turnOffSectionAnalysis = False')
                text += '''
# Armothy adapter: never close unsaved work, and return to the original saved
# version after rendering historical versions. Native analysis state is owned
# by each opened version; obsolete private neu_* APIs are not required.
_armothy_collect_versions = VersionTimelapse.collectFrames
def _armothy_safe_versions(self):
    original = app.activeDocument
    if original.isModified:
        raise RuntimeError('Save current work before version-history rendering; unsaved changes will not be discarded')
    source = original.dataFile
    camera = app.activeViewport.camera
    try:
        self._turnOffSectionAnalysis = False
        return _armothy_collect_versions(self)
    finally:
        if original.isValid:
            original.activate()
        else:
            current = app.activeDocument
            if current and current.dataFile and current.dataFile.id == source.id:
                current.close(False)
            app.documents.open(source, True)
        app.activeViewport.camera = camera
VersionTimelapse.collectFrames = _armothy_safe_versions
'''
            path.write_text(text)
        if entry['repository']=='Fusion360-Scripts':
            path=stage/(entry['name']+'.py');text=path.read_text()
            prefix='import sys\nsys.path.insert(0, '+repr(str(ROOT/'plugins/armothy'))+')\nimport fusion_camera_compat as _armothy_camera\n'
            text=prefix+text.replace('app = adsk.core.Application.get()',
                'app = _armothy_camera.application(adsk.core.Application.get())')
            path.write_text(text)
        sources={str(p.relative_to(stage)):hash_file(p) for p in sorted(stage.rglob('*'))
                 if p.is_file() and p.suffix in ('.py','.manifest')}
        rows.append(dict(entry,manifest_id=manifest['id'],entrypoint_sha256=hash_file(stage/(entry['name']+'.py')),
                         installed_sources=sources,source_conflict_backups=backups))
    return rows

def fingerprint(path):
    path=Path(path)
    if path.is_symlink():return {'kind':'symlink','target':os.readlink(path)}
    if path.is_file():return {'kind':'file','sha256':hash_file(path)}
    if path.exists():return {'kind':'directory'}
    return None

def allowed_destination(destination,plan):
    p=Path(destination).absolute()
    allowed={Path(row['destination']).absolute() for row in plan}
    if p not in allowed:raise ValueError('Unplanned Fusion registration destination')
    # The destination can itself be the managed symlink; parent redirects must
    # resolve to the known Fusion directory, never to an arbitrary location.
    if p.parent.resolve()!=p.parent:raise ValueError('Registration parent is redirected by a symlink')
    return p

def register(plan,state_path=STATE):
    state_path.parent.mkdir(parents=True,exist_ok=True)
    previous=json.loads(state_path.read_text()) if state_path.exists() else {'files':[]}
    known={row['destination']:row for row in previous['files']}
    journal=[];run=uuid.uuid4().hex
    try:
        for row in plan:
            target=allowed_destination(row['destination'],plan);source=within_repo(row['source'])
            before=fingerprint(target)
            desired={'kind':'symlink','target':str(source)} if row['kind']=='symlink' else {'kind':'file','sha256':hash_file(source)}
            if before==desired:
                journal.append(known.get(str(target),dict(row,installed=desired,backup=None)))
                continue
            if target.exists() and target.is_dir() and not target.is_symlink():
                raise RuntimeError('Refusing to replace an unrelated directory: '+str(target))
            if str(target) in known and before!=known[str(target)]['installed']:
                raise RuntimeError('Managed destination changed outside installer: '+str(target))
            backup=None
            original_backup=known.get(str(target),{}).get('backup')
            if before:
                backup=diagnostic_path(f'installation/backups/{run}/{len(journal)}')
                backup.parent.mkdir(parents=True,exist_ok=True)
                if target.is_symlink():backup.symlink_to(os.readlink(target))
                else:shutil.copy2(target,backup)
            record=dict(row,installed=desired,backup=original_backup or (str(backup) if backup else None),
                transaction_backup=str(backup) if backup else None,changed=True)
            journal.append(record)
            target.parent.mkdir(parents=True,exist_ok=True)
            if target.is_symlink() or target.is_file():target.unlink()
            if row['kind']=='symlink':target.symlink_to(source,target_is_directory=True)
            else:shutil.copy2(source,target)
        state={'files':[{k:v for k,v in row.items() if k not in ('transaction_backup','changed')} for row in journal],
            'fusion_app':str(active_app()),'repositories':{n:source_revision(n) for n in REPOSITORIES}}
        tmp=state_path.with_suffix('.new');tmp.write_text(json.dumps(state,indent=2));tmp.replace(state_path)
        return state
    except Exception:
        for row in reversed(journal):
            if not row.get('changed'):continue
            target=Path(row['destination'])
            if target.is_symlink() or target.is_file():target.unlink()
            if row.get('transaction_backup'):
                backup=Path(row['transaction_backup'])
                if backup.is_symlink():target.symlink_to(os.readlink(backup))
                else:shutil.copy2(backup,target)
        raise

def uninstall(state_path=STATE):
    state=json.loads(state_path.read_text())
    clients=state.get('clients')
    if clients:
        for item in clients['skills']:
            if fingerprint(item['destination'])!=item['installed']:raise RuntimeError('Refusing to remove changed skill: '+item['destination'])
        config=Path(clients['config']);text=config.read_text()
        if clients['block'] not in text:raise RuntimeError('Managed MCP configuration changed; uninstall refused before removing files')
    # Preflight everything before removing a single managed file.
    for row in state['files']:
        if fingerprint(row['destination'])!=row['installed']:raise RuntimeError('Refusing to remove changed destination: '+row['destination'])
    for row in reversed(state['files']):
        target=Path(row['destination']);target.unlink()
        if row.get('backup'):
            backup=Path(row['backup'])
            if backup.is_symlink():target.symlink_to(os.readlink(backup))
            else:shutil.copy2(backup,target)
    if clients:
        for item in clients['skills']:Path(item['destination']).unlink()
        config.write_text(text.replace(clients['block'],'',1).rstrip()+'\n')
    state_path.rename(state_path.with_name('uninstalled-'+uuid.uuid4().hex+'.json'))


def verification_errors(state):
    errors=[row['destination'] for row in state['files'] if fingerprint(row['destination'])!=row['installed']]
    if state['fusion_app']!=str(active_app()):errors.append('Fusion version changed: reinstall ThreadData')
    for entry in state.get('native_entries',[]):
        folder=Path(entry['stage'])
        for relative,expected in entry.get('installed_sources',{}).items():
            path=folder/relative
            if not path.is_file() or hash_file(path)!=expected:errors.append(entry['name']+': installed source changed: '+relative)
    for repository,entry in state.get('dependencies',{}).items():
        python=Path(entry['python'])
        if not python.is_file():errors.append(repository+': isolated interpreter is missing');continue
        check=subprocess.run([str(python),'-B','-m','pip','check'],capture_output=True,text=True,timeout=60,cwd=ROOT)
        if check.returncode:errors.append(repository+': '+check.stdout.strip()+' '+check.stderr.strip())
    return errors

def environment(name):
    path=runtime_path('toolkit/environments/'+name)
    python=path/'bin/python'
    # macOS hardened-runtime Python must retain its signed executable location.
    # A copied uv-managed Python can abort before ensurepip even starts.
    for binary in (path/'bin').glob('python*') if (path/'bin').exists() else ():
        if binary.is_file() and not binary.is_symlink():binary.unlink()
    if not python.exists() or not list((path/'lib').glob('python*/site-packages/pip')):
        base=preferred_python312()
        # Invoke the canonical resolved Python 3.12 interpreter with --symlinks so
        # all repo virtualenvs stay consistent.
        subprocess.run([str(base),'-B','-m','venv','--symlinks',str(path)],check=True,cwd=ROOT)
    return python

def pip(python,*requirements):
    name='toolkit-nerf.lock' if python.parent.parent.name=='360fusionnerf' else 'toolkit-stltosolid.lock'
    lock=ROOT/'plugins/armothy'/name
    constraints=['--constraint',str(lock)] if lock.is_file() else []
    subprocess.run([str(python),'-B','-m','pip','install','--no-cache-dir','--disable-pip-version-check',*constraints,*requirements],check=True,cwd=ROOT)

def stage_research():
    stage=runtime_path('toolkit/research/360FusionNeRF')
    copy_tree(ROOT/'tools/360FusionNeRF',stage)
    for filename in ('run_nerf.py','run_nerf_vit.py'):
        path=stage/filename
        text=path.read_text().replace("torch.set_default_tensor_type('torch.cuda.FloatTensor')",
            "torch.set_default_device(device)")
        path.write_text(text)
    path=stage/'run_nerf_helpers.py'
    replace_required(path,'from torchsearchsorted import searchsorted','searchsorted = torch.searchsorted')
    # LPIPS eagerly downloads a VGG model on import upstream. Defer until a
    # caller actually requests that research metric; do not fake its result.
    replace_required(path,"lpips = LearnedPerceptualImagePatchSimilarity(net_type='vgg')",
        "def lpips(*args, **kwargs):\n    global _lpips\n    if '_lpips' not in globals(): _lpips = LearnedPerceptualImagePatchSimilarity(net_type='vgg')\n    return _lpips(*args, **kwargs)")
    path=stage/'load_st3d.py';path.write_text(path.read_text().replace('np.float)','float)'))
    return stage

def install_dependencies(names):
    results={}
    if 'stlToSolid' in names:
        python=environment('stltosolid');stage=runtime_path('toolkit/packages/stlToSolid')
        copy_tree(ROOT/'tools/stlToSolid',stage)
        pip(python,str(stage)+'[mcp]')
        results['stlToSolid']={'python':str(python),'package_source':str(stage)}
    if '360FusionNeRF' in names:
        python=environment('360fusionnerf');stage=stage_research()
        # Modern equivalent runtime; tensorboard 1.14 is unused by these source
        # files and cannot be installed on current Apple Silicon Python.
        pip(python,'setuptools<81','wheel','torch','torchvision','torchmetrics','imageio','imageio-ffmpeg',
            'matplotlib','numpy','configargparse','tensorboard','tqdm','opencv-python','ftfy','wandb',
            'regex','timm','fire','lpips','gdown','ray')
        pip(python,'--no-build-isolation',str(stage/'CLIP'))
        results['360FusionNeRF']={'python':str(python),'source':str(stage),'device':'cpu',
            'adaptations':['native torch.searchsorted','CPU-compatible default device','lazy LPIPS weights','modern tensorboard','numpy float alias']}
    return results

def preflight():
    for name in REPOSITORIES:
        source=ROOT/'tools'/name
        if not source.is_dir():raise FileNotFoundError(source)
        source_revision(name)
    for path in __import__('toolkit_inventory').thread_sources():ET.parse(path)
    return registration_plan()

def configure_clients(include_stltosolid=False):
    skills=[]
    for name in ('fusion-assembly-guide','fusion-parts-editor'):
        source=ROOT/'plugins/armothy/skills'/name;target=ROOT/'.agents/skills'/name
        if target.is_symlink() and target.resolve()==source:
            skills.append({'destination':str(target),'installed':fingerprint(target)});continue
        if target.exists() or target.is_symlink():raise RuntimeError('Preserve existing skill: '+str(target))
        target.parent.mkdir(parents=True,exist_ok=True)
        target.symlink_to(Path('../../plugins/armothy/skills')/name,target_is_directory=True)
        skills.append({'destination':str(target),'installed':fingerprint(target)})
    path=ROOT/'.codex/config.toml';text=path.read_text()
    begin,end='# BEGIN ARMOTHY TOOLKIT CONFIG','# END ARMOTHY TOOLKIT CONFIG'
    if begin in text:
        start=text.index(begin);stop=text.index(end,start)+len(end);text=text[:start]+text[stop:]
    elif '[mcp_servers.stltosolid]' in text:raise RuntimeError('Existing stltosolid config needs explicit merge')
    block=''
    stltosolid_py=runtime_path('toolkit/environments/stltosolid')/'bin/python'
    if include_stltosolid or stltosolid_py.is_file():
        q=json.dumps
        block=f'''{begin}
[mcp_servers.stltosolid]
command = {q(str(runtime_path('venv')/'bin/python'))}
args = ["-B", {q(str(ROOT/'plugins/armothy/stltosolid_launch.py'))}]
cwd = {q(str(ROOT))}
enabled = true
startup_timeout_sec = 60
tool_timeout_sec = 300
{end}
'''
        path.write_text(text.rstrip()+'\n\n'+block)
    else:
        path.write_text(text.rstrip()+'\n')
    # Keep .gemini/settings.json aligned with stltosolid opt-in state.
    gemini_path=ROOT/'.gemini/settings.json'
    if gemini_path.is_file():
        gdoc=json.loads(gemini_path.read_text())
        servers=gdoc.setdefault('mcpServers',{})
        if include_stltosolid or stltosolid_py.is_file():
            servers['stltosolid']={
                'command':str(runtime_path('venv')/'bin/python'),
                'args':['-B',str(ROOT/'plugins/armothy/stltosolid_launch.py')],
                'cwd':str(ROOT),
                'timeout':300000,
            }
        else:
            servers.pop('stltosolid',None)
        gemini_path.write_text(json.dumps(gdoc,indent=2)+'\n')
    return {'skills':skills,'config':str(path),'block':block}

def main():
    parser=argparse.ArgumentParser(description='Optional Armothy toolkit installer (heavy environments 360FusionNeRF and stlToSolid are opt-in via --names).')
    parser.add_argument('action',choices=['plan','install','dependencies','verify','uninstall'])
    parser.add_argument('--names',nargs='*',choices=REPOSITORIES,help='Opt-in toolkit environments to install (e.g. --names stlToSolid 360FusionNeRF)')
    args=parser.parse_args();configure_environment()
    if args.action=='uninstall':uninstall();return
    plan=preflight()
    if args.action=='plan':print(json.dumps({'repositories':list(REPOSITORIES),'opt_in_environments':['stlToSolid','360FusionNeRF'],'registrations':plan},indent=2));return
    if args.action=='dependencies':
        if not args.names:
            print(json.dumps({'skipped':True,'reason':'Heavy toolkit environments (stlToSolid, 360FusionNeRF) are opt-in; pass --names stlToSolid and/or --names 360FusionNeRF to install them.'},indent=2))
            return
        result=install_dependencies(set(args.names))
        path=diagnostic_path('installation/dependencies.json');path.parent.mkdir(parents=True,exist_ok=True)
        old=json.loads(path.read_text()) if path.exists() else {};old.update(result);path.write_text(json.dumps(old,indent=2))
        if 'stlToSolid' in result:
            configure_clients(include_stltosolid=True)
        print(json.dumps(result,indent=2));return
    if args.action=='install':
        entries=stage_native();state=register(plan)
        requested=set(args.names or ())
        state['dependencies']=install_dependencies(requested) if requested else {}
        state['clients']=configure_clients(include_stltosolid='stlToSolid' in requested)
        state['native_entries']=entries;STATE.write_text(json.dumps(state,indent=2))
        print(json.dumps({'registered':len(plan),'repositories':len(REPOSITORIES),'opt_in_installed':sorted(requested),'state':str(STATE),'live_qualification':'required'},indent=2));return
    state=json.loads(STATE.read_text())
    errors=verification_errors(state)
    print(json.dumps({'registration_verified':not errors,'errors':errors,'live_qualification':'separate required gate'},indent=2))
    if errors:raise SystemExit(1)

if __name__=='__main__':main()
