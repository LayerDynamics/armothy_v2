"""Slice staged Fusion meshes with Orca CLI and record exact input hashes.

STEP manifests use Fusion-generated slicing meshes tied to native STEP hashes.
Run release_package.py prepare and CAD/fusion_release.py first.
The three JSON profiles must be approved P1S machine/process/filament profiles.
Outputs remain in .armothy-runtime until release_package.py finalizes them.
"""

import argparse
import hashlib
import json
import subprocess
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
from zipfile import ZipFile


ROOT = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT / "plugins/armothy"))
from policy import configure_environment, within_repo, diagnostic_path
configure_environment()
WORK = within_repo(ROOT / ".armothy-runtime/fusion-release")
STAGE = WORK / "stage"
MANIFEST = ROOT / "Print/Orca/manifest.json"
REQUIRED = {"wall_loops": "3", "top_shell_layers": "3",
            "bottom_shell_layers": "3", "sparse_infill_density": "15%",
            "sparse_infill_pattern": "gyroid", "brim_width": "5",
            "brim_object_gap": "0.1"}


def profile_seed(source,destination,models):
    """Retain current settings and package only exact supplied binary STL meshes.

    Orca rejects a settings-only empty 3MF. Read native STL float32 vertices
    exactly; this packaging step introduces no geometric transform or repair.
    """
    with ZipFile(source) as archive:
        settings=archive.read('Metadata/project_settings.config')
    values=json.loads(settings)
    if 'P1S' not in str(values.get('printer_settings_id','')):raise RuntimeError('Source job is not a P1S project')
    if [float(v) for v in values.get('nozzle_diameter',[])]!=[.4]:raise RuntimeError('Source job does not use one 0.4 mm nozzle')
    if not models:raise ValueError('A profile seed requires the actual new STL inputs')
    namespace='http://schemas.microsoft.com/3dmanufacturing/core/2015/02'
    ET.register_namespace('',namespace)
    tag=lambda name:'{'+namespace+'}'+name
    model=ET.Element(tag('model'),unit='millimeter')
    ET.SubElement(model,tag('metadata'),name='BambuStudio:3mfVersion').text='1'
    resources=ET.SubElement(model,tag('resources'));build=ET.SubElement(model,tag('build'))
    objects={};settings_model=ET.Element('config');packaged=[]
    for filename in models:
        path=Path(filename);data=path.read_bytes();count=struct.unpack_from('<I',data,80)[0]
        if count==0 or len(data)!=84+50*count:raise RuntimeError('Expected an exact binary native STL: '+str(path))
        if str(path) not in objects:
            identifier=len(objects)+1;objects[str(path)]=identifier
            node=ET.SubElement(resources,tag('object'),id=str(identifier),type='model',name=path.name)
            mesh=ET.SubElement(node,tag('mesh'));vertices=ET.SubElement(mesh,tag('vertices'));triangles=ET.SubElement(mesh,tag('triangles'))
            lookup={};faces=[]
            for index in range(count):
                coordinates=struct.unpack_from('<9f',data,84+index*50+12);face=[]
                for offset in (0,3,6):
                    point=coordinates[offset:offset+3]
                    if point not in lookup:
                        lookup[point]=len(lookup)
                        ET.SubElement(vertices,tag('vertex'),**dict(zip(('x','y','z'),map(repr,point))))
                    face.append(lookup[point])
                faces.append(face)
            for face in faces:ET.SubElement(triangles,tag('triangle'),**dict(zip(('v1','v2','v3'),map(str,face))))
            obj=ET.SubElement(settings_model,'object',id=str(identifier))
            ET.SubElement(obj,'metadata',key='name',value=path.name)
            part=ET.SubElement(obj,'part',id=str(identifier),subtype='normal_part')
            ET.SubElement(part,'metadata',key='name',value=path.name)
            packaged.append({'file':path.name,'sha256':digest(path),'triangles':count,'object_id':identifier})
        ET.SubElement(build,tag('item'),objectid=str(objects[str(path)]))
    types='<?xml version="1.0"?><Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/><Default Extension="config" ContentType="application/octet-stream"/></Types>'
    rels='<?xml version="1.0"?><Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>'
    with ZipFile(destination,'w') as archive:
        for name,data in {'[Content_Types].xml':types,'_rels/.rels':rels,'3D/3dmodel.model':ET.tostring(model,encoding='utf-8',xml_declaration=True),
                          'Metadata/project_settings.config':settings,'Metadata/model_settings.config':ET.tostring(settings_model,encoding='utf-8',xml_declaration=True)}.items():archive.writestr(name,data)
    return {'source_job_sha256':digest(source),'settings_sha256':hashlib.sha256(settings).hexdigest(),
            'filament_settings_id':values.get('filament_settings_id'),'model_objects':len(objects),
            'instances':len(models),'native_stl_inputs':packaged,'old_geometry_objects':0,'toolpaths':0}


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--machine", type=Path)
    parser.add_argument("--process", type=Path)
    parser.add_argument("--filament", type=Path)
    parser.add_argument('--current-profiles',action='store_true',help='Preserve the exact current 3MF machine/process/material settings, with all old geometry removed')
    parser.add_argument("--orca", type=Path, default=Path("/Applications/OrcaSlicer.app/Contents/MacOS/OrcaSlicer"))
    args = parser.parse_args()
    if args.current_profiles:
        if any((args.machine,args.process,args.filament)):parser.error('Choose current profiles or three explicit profiles')
    elif not all((args.machine,args.process,args.filament)):parser.error('Provide all three profiles, or --current-profiles')
    else:
        args.machine = args.machine.resolve()
        args.process = args.process.resolve()
        args.filament = args.filament.resolve()
    args.orca = args.orca.resolve()
    manifest = json.loads(MANIFEST.read_text())
    fusion = json.loads((STAGE / "fusion_export_receipt.json").read_text())
    profiles = {} if args.current_profiles else {key: digest(getattr(args, key)) for key in ("machine", "process", "filament")}
    if not args.current_profiles:
        machine = json.loads(args.machine.read_text())
        if "P1S" not in str(machine.get("printer_model", "")) and "P1S" not in str(machine.get("name", "")):
            raise RuntimeError("Machine profile does not identify a Bambu P1S")
    is_step = 'step_by_part' in manifest
    if is_step and (fusion.get('schema') != 'step' or fusion.get('reopened') is not True
                    or fusion.get('motion_verified') is not True
                    or fusion.get('lineage') != 'urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA'):
        raise RuntimeError('Run release_package.py prepare and native CAD/fusion_release.py for STEP slicing meshes')
    if is_step and set(fusion.get('parts', {})) != {Path(row['file']).name for row in manifest['step_by_part'].values()}:
        raise RuntimeError('Native receipt must cover exactly the current STEP parts')
    (STAGE / 'orca_slice_receipt.json').unlink(missing_ok=True)
    jobs = {}
    for group in manifest["groups"]:
        group = dict(group)
        group.setdefault('file', group.get('plate_group', '') + '.3mf')
        rows = manifest['step_by_part' if is_step else 'stl_by_part']
        inputs = []
        steps = {}
        for part in group['parts']:
            row = rows[part]
            name = Path(row['file']).name
            proof = fusion['parts'][name]
            if proof.get('version_id') != fusion.get('version_id'):
                raise RuntimeError('Slicing mesh source version differs: ' + name)
            if is_step:
                if digest(STAGE / name) != proof['step_sha256']:
                    raise RuntimeError('Staged STEP changed: ' + name)
                steps[name] = proof['step_sha256']
                mesh_name = proof['mesh_file']
                if Path(mesh_name).name != mesh_name or not mesh_name.endswith('.stl'):
                    raise RuntimeError('Invalid native slicing mesh filename')
            else:
                mesh_name = name
            inputs.append({**row, 'file': mesh_name, 'mesh_sha256': proof['mesh_sha256']})
        meshes = {row['file']: row['mesh_sha256'] for row in inputs}
        for name, expected in meshes.items():
            if digest(STAGE / name) != expected:
                raise RuntimeError("Staged mesh changed: " + name)
        models = [str(STAGE / row["file"]) for row in inputs for _ in range(row["quantity"])]
        output = within_repo(STAGE / group["file"])
        if output.parent != STAGE:
            raise RuntimeError('Orca output must remain directly in the release stage')
        output.unlink(missing_ok=True)
        profile_args=[]
        if args.current_profiles:
            seeds=within_repo(WORK/'profile-seeds');seeds.mkdir(exist_ok=True)
            seed=seeds/group['file'];profiles=profile_seed(ROOT/'Print/Orca'/group['file'],seed,models)
            models=[str(seed)]
        else:profile_args=['--load-settings',f'{args.machine};{args.process}','--load-filaments',str(args.filament)]
        data_dir=within_repo(WORK/'orca-data');data_dir.mkdir(exist_ok=True)
        argv = [str(args.orca),'--datadir',str(data_dir), *models,*profile_args,
                "--wall-loops=3", "--top-shell-layers=3", "--bottom-shell-layers=3",
                "--sparse-infill-density=15%", "--sparse-infill-pattern=gyroid",
                "--brim-width=5", "--brim-object-gap=0.1", "--brim-type=outer_only",
                '--strict','--outputdir',str(STAGE),'--export-statistics',
                "--orient=1", "--arrange=1", "--slice=0", "--export-3mf", output.name]
        result = subprocess.run(argv, capture_output=True, text=True, timeout=1800, cwd=WORK)
        log = diagnostic_path('slicing/' + output.stem + '.slice.log')
        log.parent.mkdir(parents=True,exist_ok=True)
        log.write_text(json.dumps({"argv": argv, "returncode": result.returncode,
                                   "stdout": result.stdout, "stderr": result.stderr}, indent=2))
        if result.returncode != 0 or not output.is_file():
            raise RuntimeError("Orca failed for " + group["file"] + "; see " + str(log))
        with ZipFile(output) as archive:
            settings = json.loads(archive.read("Metadata/project_settings.config"))
            for key, value in REQUIRED.items():
                if settings.get(key) != value:
                    raise RuntimeError(f"{output.name}: {key} differs from P1S release setting")
            if settings.get("brim_type") not in ("outer_only", "outer_and_inner"):
                raise RuntimeError(output.name + ": missing outer brim")
            gcode = [name for name in archive.namelist() if name.endswith(".gcode")]
            if not gcode or not any(b"; FEATURE: Brim" in archive.read(name) for name in gcode):
                raise RuntimeError(output.name + ": missing sliced brim toolpath")
        jobs[group["file"]] = {"sha256": digest(output), "version_id": fusion["version_id"],
                               "input_meshes": meshes, "input_steps": steps,
                               "version_number": fusion.get("version_number"), "sliced": True,
                               "embedded_gcode_plates": len(gcode), "profiles": profiles,
                               "log": str(log)}
        print("Sliced", group["file"], "from", len(models), "Fusion mesh instances", flush=True)
    (STAGE / "orca_slice_receipt.json").write_text(json.dumps(jobs, indent=2))


if __name__ == "__main__":
    main()
