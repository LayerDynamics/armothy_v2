"""STEP release orchestration, including tamper rejection and rollback."""
import contextlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
from zipfile import ZipFile

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import release_package as release
import slice_current as slicer


class StepWorkflowTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.work = self.root / 'work'
        self.stage = self.work / 'stage'
        self.stage.mkdir(parents=True)
        self.manifest_path = self.root / 'Print/Orca/manifest.json'
        self.manifest_path.parent.mkdir(parents=True)
        self.mapping_path = self.root / 'CAD/fusion_print_map.json'
        self.mapping_path.parent.mkdir(parents=True)
        self.archive = self.root / 'CAD/UR_Coaxial/Armothy_UR_Coaxial_Modular_Full_6DOF.f3d'
        self.archive.parent.mkdir(parents=True)
        self.archive.write_bytes(b'old archive')
        self.step = self.root / 'CAD/UR_Coaxial/parts/base/a.step'
        self.step.parent.mkdir(parents=True)
        self.step.write_bytes(b'old step')
        self.manifest = {'source_native_export': '../../CAD/UR_Coaxial/' + self.archive.name,
                         'step_by_part': {'a': {'file': '../../CAD/UR_Coaxial/parts/base/a.step',
                                               'quantity': 2, 'sha256': release.digest(self.step)}},
                         'groups': [{'plate_group': 'plate_a', 'parts': ['a']}]}
        self.manifest_path.write_text(json.dumps(self.manifest))
        self.mapping_path.write_text(json.dumps({'a.step': {'step_file': str(self.step.relative_to(self.root)),
                                                           'occurrence': 'Base:1', 'body': 'a'}}))
        self.stack = contextlib.ExitStack()
        self.addCleanup(self.stack.close)
        for module in (release, slicer):
            for name, value in [('ROOT', self.root), ('WORK', self.work), ('STAGE', self.stage),
                                ('MANIFEST', self.manifest_path), ('within_repo', lambda p: Path(p).resolve()),
                                ('diagnostic_path', lambda p: self.root / 'evidence' / p)]:
                self.stack.enter_context(patch.object(module, name, value))
        self.stack.enter_context(patch.object(release, 'MAPPING', self.mapping_path))
        self.check = self.stack.enter_context(patch.object(release, 'check'))
        (self.stage / self.archive.name).write_bytes(b'new archive')
        (self.stage / 'a.step').write_bytes(b'new step')
        (self.stage / 'a.stl').write_bytes(b'native mesh')
        self.receipt = {'schema': 'step', 'lineage': 'urn:adsk.wipprod:dm.lineage:tXvFzZ6FQ9S5XOHQdrGMWA',
                        'reopened': True, 'motion_verified': True, 'version_number': 23,
                        'version_id': 'urn:adsk.test?version=23',
                        'fusion_export_sha256': release.digest(self.stage / self.archive.name),
                        'parts': {'a.step': {'version_id': 'urn:adsk.test?version=23', 'mesh_file': 'a.stl',
                                             'step_sha256': release.digest(self.stage / 'a.step'),
                                             'mesh_sha256': release.digest(self.stage / 'a.stl')}}}
        (self.stage / 'fusion_export_receipt.json').write_text(json.dumps(self.receipt))

    def test_prepare_uses_step_map_and_canonical_archive(self):
        release.prepare()
        request = json.loads((self.work / 'request.json').read_text())
        self.assertEqual(request['schema'], 'step')
        self.assertEqual(set(request['parts']), {'a.step'})
        self.assertEqual(request['archive'], self.archive.name)

    def test_install_steps_preserves_orca_and_updates_mapping(self):
        old = self.manifest_path.parent / 'existing.3mf'
        old.write_bytes(b'keep')
        release.install_steps()
        self.assertEqual(self.step.read_bytes(), b'new step')
        self.assertEqual(old.read_bytes(), b'keep')
        manifest = json.loads(self.manifest_path.read_text())
        self.assertEqual(manifest['fusion_release']['status'], 'awaiting_user_slicing')
        self.assertEqual(json.loads(self.mapping_path.read_text())['a.step']['sha256'], release.digest(self.step))

    def test_tampered_step_is_rejected_before_install(self):
        (self.stage / 'a.step').write_bytes(b'tampered')
        with self.assertRaisesRegex(RuntimeError, 'Staged STEP'):
            release.install_steps()
        self.assertEqual(self.step.read_bytes(), b'old step')

    def test_failed_gate_rolls_back_all_installed_files(self):
        original = self.manifest_path.read_bytes(), self.mapping_path.read_bytes()
        self.check.side_effect = SystemExit('gate failed')
        with self.assertRaises(SystemExit):
            release.install_steps()
        self.assertEqual(self.step.read_bytes(), b'old step')
        self.assertEqual(self.archive.read_bytes(), b'old archive')
        self.assertEqual((self.manifest_path.read_bytes(), self.mapping_path.read_bytes()), original)

    def test_slice_rejects_wrong_native_lineage(self):
        self.receipt['lineage'] = 'wrong'
        (self.stage / 'fusion_export_receipt.json').write_text(json.dumps(self.receipt))
        with patch.object(sys, 'argv', ['slice_current.py', '--current-profiles']), patch.object(slicer.subprocess, 'run') as run:
            with self.assertRaisesRegex(RuntimeError, 'native CAD/fusion_release'):
                slicer.main()
            run.assert_not_called()

    def test_slice_step_quantities_and_finalize(self):
        machine, process, filament = [self.root / (name + '.json') for name in ('machine', 'process', 'filament')]
        machine.write_text(json.dumps({'printer_model': 'Bambu P1S'}))
        process.write_text('{}')
        filament.write_text('{}')
        def run(argv, **kwargs):
            self.assertEqual(argv.count(str(self.stage / 'a.stl')), 2)
            self.assertFalse(any(arg.endswith('.step') for arg in argv))
            with ZipFile(self.stage / 'plate_a.3mf', 'w') as archive:
                archive.writestr('Metadata/project_settings.config', json.dumps({**slicer.REQUIRED, 'brim_type': 'outer_only'}))
                archive.writestr('Metadata/plate_1.gcode', '; FEATURE: Brim')
            return type('Result', (), {'returncode': 0, 'stdout': '', 'stderr': ''})()
        with patch.object(sys, 'argv', ['slice_current.py', '--machine', str(machine), '--process', str(process), '--filament', str(filament)]), patch.object(slicer.subprocess, 'run', side_effect=run):
            slicer.main()
        jobs = json.loads((self.stage / 'orca_slice_receipt.json').read_text())
        self.assertEqual(jobs['plate_a.3mf']['input_steps'], {'a.step': release.digest(self.stage / 'a.step')})
        release.finalize()
        self.check.assert_called_with(require_sliced=True)
        self.assertTrue((self.manifest_path.parent / 'plate_a.3mf').exists())
        self.assertEqual(json.loads(self.manifest_path.read_text())['status'], 'sliced_verified')


if __name__ == '__main__':
    unittest.main()
