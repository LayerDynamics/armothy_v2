"""Pinned inventory of every requested third-party tool; no network discovery."""
from pathlib import Path
from policy import ROOT, runtime_path

REPOSITORIES=('360FusionNeRF','assembly-guide','ChangeComparer_Python','CustomThreads',
    'cycloidal-gears','Fusion-360-FDM-threads','fusion2urdf','fusion2urdf-ros2',
    'Fusion360','Fusion360-Scripts','Fusion360CaptiveJointAddin','Fusion360DevTools',
    'Fusion360PrinterMaterials','stlToSolid')

# repo, path within repo, entry-point basename, Fusion kind
NATIVE=(
    ('ChangeComparer_Python','','ChangeComparer_Python','addin'),
    ('Fusion360CaptiveJointAddin','','CaptiveJointAddin','addin'),
    ('Fusion360DevTools','','Fusion360DevTools','addin'),
    ('cycloidal-gears','','CycloidalGear','script'),
    ('fusion2urdf','URDF_Exporter','URDF_Exporter','script'),
    ('fusion2urdf-ros2','URDF_Exporter_Ros2','URDF_Exporter_Ros2','script'),
    ('Fusion360','Add-IN/ACDC4Robot','ACDC4Robot','addin'),
    ('Fusion360','scripts/fusion_joint_diagnostics','fusion_joint_diagnostics','script'),
    *[('Fusion360-Scripts',f'{name}/{name}',name,'script') for name in
       ('Print-Camera-State','Spin-Animation','Design-History-Animation','Design-Version-Timelapse')])

def native_entries():
    return [{'repository':repo,'source':str(ROOT/'tools'/repo/path),'name':name,'kind':kind,
        'stage':str(runtime_path('toolkit/native/'+name))} for repo,path,name,kind in NATIVE]

def thread_sources():
    return sorted([*(ROOT/'tools/CustomThreads').glob('*.xml'),
                   *(ROOT/'tools/Fusion-360-FDM-threads').glob('*.xml')])

def active_app():
    path=Path.home()/'Library/Application Support/Autodesk/webdeploy/production/Autodesk Fusion.app'
    app=path.resolve()
    if app.name!='Autodesk Fusion.app' or not app.is_dir():raise RuntimeError('Cannot locate active Fusion app bundle')
    return app

def thread_directory():
    folder=active_app()/'Contents/Libraries/Applications/Fusion/Fusion/Server/Fusion/Configuration/ThreadData'
    if not folder.is_dir():raise RuntimeError('Active Fusion ThreadData directory not found: '+str(folder))
    return folder

def registration_plan():
    base=Path.home()/'Library/Application Support/Autodesk/Autodesk Fusion 360/API'
    rows=[{'kind':'symlink','source':entry['stage'],
        'destination':str(base/('AddIns' if entry['kind']=='addin' else 'Scripts')/entry['name'])}
        for entry in native_entries()]
    rows.extend({'kind':'copy','source':str(source),'destination':str(thread_directory()/source.name)} for source in thread_sources())
    return rows
