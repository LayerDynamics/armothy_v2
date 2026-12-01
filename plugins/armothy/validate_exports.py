"""Numerically read back owned articulated exporter acceptance fixtures."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from policy import diagnostic_path


def validate(directory):
    import trimesh
    roots=[ET.parse(p).getroot() for p in list(directory.rglob('*.xacro'))+list(directory.rglob('*.urdf'))]
    joints=[j for root in roots for j in root.findall('joint') if j.attrib.get('type') in ('continuous','revolute')]
    assert len(joints)==1, 'Expected one articulated joint'
    joint=joints[0];parent=joint.find('parent').attrib['link'];child=joint.find('child').attrib['link']
    assert parent=='base_link' and child.startswith('arm_link'), 'Wrong parent/child relationship'
    links={link.attrib['name'] for root in roots for link in root.findall('link')}
    assert parent in links and child in links
    axis=[float(x) for x in joint.find('axis').attrib['xyz'].split()]
    assert abs(sum(x*x for x in axis)-1)<1e-6
    meshes={p.name:p for p in directory.rglob('*.stl')};observed={}
    for root in roots:
        for link in root.findall('link'):
            node=link.find('visual/geometry/mesh')
            if node is None:continue
            path=meshes[Path(node.attrib['filename']).name]
            scale=[float(x) for x in node.attrib.get('scale','1 1 1').split()]
            assert scale==[.001,.001,.001], 'Fusion STL millimeters must convert to URDF meters'
            extents=sorted(trimesh.load(path,force='mesh').extents.tolist())
            expected=[10,10,10] if link.attrib['name']=='base_link' else [10,10,30]
            assert all(abs(a-b)<1e-4 for a,b in zip(extents,expected)), (path,extents,expected)
            observed[link.attrib['name']]={'mesh_mm':extents,'xml_scale_to_m':scale}
    assert len(observed)==2
    return {'passed':True,'parent':parent,'child':child,'axis':axis,'links':observed,
        'scope':'Fixture geometry, joint relationships, XML and mesh units; no ROS/simulator runtime qualification.'}


def main():
    base=diagnostic_path('qualification');results={}
    for repository,folder in [('fusion2urdf','URDF_Exporter'),('fusion2urdf-ros2','URDF_Exporter_Ros2')]:
        candidates=sorted(base.glob('review_*/'+folder),key=lambda p:p.stat().st_mtime)
        if not candidates:raise RuntimeError('No native fixture export for '+repository)
        results[repository]=dict(validate(candidates[-1]),source=str(candidates[-1]))
    path=base/'exporter-readback.json';path.write_text(json.dumps(results,indent=2))
    print(json.dumps({'evidence':str(path),'passed':all(r['passed'] for r in results.values())}))


if __name__=='__main__':main()
