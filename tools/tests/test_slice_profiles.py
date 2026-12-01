import json
from pathlib import Path
import struct
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
from zipfile import ZipFile

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from slice_current import profile_seed


class ProfilePackagingTests(unittest.TestCase):
    def test_only_exact_supplied_mesh_and_quantity_survive_profile_reuse(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);old=root/'old.3mf';mesh=root/'new.stl';new=root/'new.3mf'
            settings={'printer_settings_id':'Bambu Lab P1S 0.4 nozzle','nozzle_diameter':['0.4'],
                      'filament_settings_id':['DREMC PLA+ @System'],'wall_loops':'3'}
            with ZipFile(old,'w') as archive:
                archive.writestr('Metadata/project_settings.config',json.dumps(settings))
                archive.writestr('3D/3dmodel.model','old geometry must never survive')
                archive.writestr('Metadata/plate_1.gcode','old toolpath must never survive')
            mesh.write_bytes(b'fixture'.ljust(80,b'\0')+struct.pack('<I',1)+
                struct.pack('<12fH',0,0,1,0,0,0,1,0,0,0,1,0,0))
            receipt=profile_seed(old,new,[str(mesh),str(mesh)])
            with ZipFile(new) as archive:
                self.assertEqual(json.loads(archive.read('Metadata/project_settings.config')),settings)
                self.assertFalse(any(name.endswith('.gcode') for name in archive.namelist()))
                model=ET.fromstring(archive.read('3D/3dmodel.model'))
            ns={'m':'http://schemas.microsoft.com/3dmanufacturing/core/2015/02'}
            self.assertEqual(len(model.findall('m:resources/m:object',ns)),1)
            self.assertEqual(len(model.findall('m:build/m:item',ns)),2)
            points=[tuple(float(v.attrib[k]) for k in ('x','y','z')) for v in model.findall('.//m:vertex',ns)]
            self.assertEqual(points,[(0,0,0),(1,0,0),(0,1,0)])
            self.assertEqual(receipt['instances'],2)
            self.assertEqual(receipt['old_geometry_objects'],0)


if __name__=='__main__':unittest.main()
