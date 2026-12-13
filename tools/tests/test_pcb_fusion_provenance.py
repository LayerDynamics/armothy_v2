"""C5: cloud identity and exported archive hash must advance together."""
import ast
import contextlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools/pcb'))
import sync_pcb_to_fusion as sync

VERSION = 'urn:adsk.wipprod:fs.file:vf.test?version=24'
SAVE = {'saved': True, 'version_number': 24, 'version_id': VERSION}


class ProvenanceTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.manifest = self.root / 'Print/Orca/manifest.json'
        self.mapping = self.root / 'CAD/fusion_print_map.json'
        self.archive = self.root / 'CAD/UR_Coaxial/Armothy_UR_Coaxial_Modular_Full_6DOF.f3d'
        self.step = self.root / 'CAD/UR_Coaxial/parts/base/a.step'
        for p in (self.manifest, self.mapping, self.archive, self.step):
            p.parent.mkdir(parents=True, exist_ok=True)
        self.archive.write_bytes(b'new archive from version 24')
        self.step.write_bytes(b'current STEP')
        self.manifest.write_text(json.dumps({'source_native_export': '../../CAD/UR_Coaxial/' + self.archive.name,
            'step_by_part': {'a': {'file': '../../CAD/UR_Coaxial/parts/base/a.step', 'sha256': 'old'}},
            'fusion_release': {'version_number': 23, 'version_id': 'old', 'reopened': True,
                               'motion_verified': True, 'orca_jobs': {'old': {}}},
            'groups': [{'parts': ['a'], 'release_status': 'sliced_verified'}]}))
        self.mapping.write_text(json.dumps({'a.step': {'step_file': str(self.step.relative_to(self.root)), 'sha256': 'old'}}))
        self.root_patch = patch.object(sync, 'REPO_ROOT', self.root)
        self.root_patch.start()
        self.addCleanup(self.root_patch.stop)

    def test_normal_save_path_updates_version_id_and_hash_together(self):
        def fusion(step, params=None):
            return SAVE if step == 'save_canonical_doc' else {}
        with patch.object(sys, 'argv', ['sync_pcb_to_fusion.py', '--no-export', '--save']), \
             patch.object(sync, '_clean_previous_views'), patch.object(sync, '_call_fusion', side_effect=fusion) as call, \
             patch.object(sync.subprocess, 'run'):
            self.assertEqual(sync.main(), 0)
        manifest = json.loads(self.manifest.read_text())
        release = manifest['fusion_release']
        self.assertEqual(release['version_number'], 24)
        self.assertEqual(release['version_id'], VERSION)
        self.assertEqual(release['fusion_export_sha256'], sync.hashlib.sha256(self.archive.read_bytes()).hexdigest())
        self.assertEqual(manifest['fusion_export_sha256'], release['fusion_export_sha256'])
        self.assertFalse(release['reopened'])
        self.assertFalse(release['motion_verified'])
        self.assertEqual(release['orca_jobs'], {})
        self.assertEqual(release['status'], 'awaiting_user_slicing')
        self.assertIn('export_updated_steps_and_f3d', [c.args[0] for c in call.call_args_list])

    def test_incomplete_or_inconsistent_identity_cannot_change_manifest(self):
        original = self.manifest.read_bytes()
        for invalid in ({}, {**SAVE, 'saved': False}, {**SAVE, 'version_id': None},
                        {**SAVE, 'version_number': True}, {**SAVE, 'version_number': 25}):
            with self.subTest(invalid=invalid), self.assertRaises(RuntimeError):
                sync._sync_manifest_hashes(invalid)
            self.assertEqual(self.manifest.read_bytes(), original)

    def test_older_version_cannot_replace_newer_provenance(self):
        with self.assertRaisesRegex(RuntimeError, 'older Fusion'):
            sync._sync_manifest_hashes({**SAVE, 'version_number': 22, 'version_id': VERSION.replace('24', '22')})

    def test_missing_archive_cannot_update_manifest(self):
        original = self.manifest.read_bytes()
        self.archive.unlink()
        with self.assertRaisesRegex(RuntimeError, 'Missing exported'):
            sync._sync_manifest_hashes(SAVE)
        self.assertEqual(self.manifest.read_bytes(), original)

    def test_call_parses_evidence_preamble_and_structured_response(self):
        output = json.dumps({'evidence': '/evidence'}) + '\n' + json.dumps({'isError': False, 'structuredContent': SAVE})
        with patch.object(sync.subprocess, 'run', return_value=types.SimpleNamespace(stdout=output)):
            self.assertEqual(sync._call_fusion('save_canonical_doc'), SAVE)

    def test_call_supports_text_response_and_rejects_tool_error(self):
        for envelope in ({'content': [{'type': 'text', 'text': json.dumps(SAVE)}]}, {'isError': True}):
            with patch.object(sync.subprocess, 'run', return_value=types.SimpleNamespace(stdout=json.dumps(envelope))):
                if envelope.get('isError'):
                    with self.assertRaises(RuntimeError):
                        sync._call_fusion('save_canonical_doc')
                else:
                    self.assertEqual(sync._call_fusion('save_canonical_doc'), SAVE)

    def test_failed_native_export_is_rejected(self):
        envelope = {'structuredContent': {'exported': {'arm.f3d': {'ok': False, 'bytes': 123}}}}
        with patch.object(sync.subprocess, 'run', return_value=types.SimpleNamespace(stdout=json.dumps(envelope))):
            with self.assertRaisesRegex(RuntimeError, 'export did not complete'):
                sync._call_fusion('export_updated_steps_and_f3d')

    def test_missing_map_cannot_publish_manifest(self):
        original = self.manifest.read_bytes()
        self.mapping.unlink()
        with self.assertRaises(FileNotFoundError):
            sync._sync_manifest_hashes(SAVE)
        self.assertEqual(self.manifest.read_bytes(), original)

    def test_subprocess_failure_prevents_response_use(self):
        with patch.object(sync.subprocess, 'run', side_effect=subprocess.CalledProcessError(1, ['call.py'])):
            with self.assertRaises(subprocess.CalledProcessError):
                sync._call_fusion('save_canonical_doc')


class NativeSaveTests(unittest.TestCase):
    def native_save(self, doc, do_events=lambda: None):
        # Execute the maintained native function with a fake Fusion boundary;
        # importing the whole module on a host requires Autodesk's Python runtime.
        tree = ast.parse((ROOT / 'CAD/UR_Coaxial/phase2_remediation.py').read_text())
        function = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'save_canonical_doc')
        module = ast.Module(body=[ast.ImportFrom(module='__future__', names=[ast.alias(name='annotations')], level=0), function], type_ignores=[])
        scope = {'adsk': types.SimpleNamespace(doEvents=do_events)}
        exec(compile(ast.fix_missing_locations(module), '<native-save>', 'exec'), scope)
        return scope['save_canonical_doc'](types.SimpleNamespace(parentDocument=doc))

    def test_completed_save_returns_number_and_id(self):
        data = types.SimpleNamespace(versionNumber=23, versionId=VERSION, isComplete=True)
        doc = types.SimpleNamespace(dataFile=data, isModified=True, name='canonical')
        def save(desc):
            data.versionNumber = 24
            doc.isModified = False
            return True
        doc.save = save
        result = self.native_save(doc)
        self.assertEqual(result['version_number'], 24)
        self.assertEqual(result['version_id'], VERSION)
        self.assertTrue(result['saved'])

    def test_async_save_waits_for_new_complete_cloud_version(self):
        data = types.SimpleNamespace(versionNumber=23, versionId='urn:adsk.test?version=23', isComplete=False)
        doc = types.SimpleNamespace(dataFile=data, isModified=True, name='canonical', save=lambda desc: True)
        def complete():
            data.versionNumber = 24
            data.versionId = VERSION
            data.isComplete = True
            doc.isModified = False
        self.assertEqual(self.native_save(doc, complete)['version_id'], VERSION)

    def test_failed_save_never_returns_old_identity(self):
        doc = types.SimpleNamespace(dataFile=types.SimpleNamespace(versionNumber=23), isModified=True, save=lambda desc: False)
        with self.assertRaisesRegex(RuntimeError, 'save failed'):
            self.native_save(doc)

    def test_pending_save_never_returns_old_identity(self):
        doc = types.SimpleNamespace(dataFile=types.SimpleNamespace(versionNumber=23, isComplete=False),
                                    isModified=True, save=lambda desc: True)
        with patch('time.monotonic', side_effect=[0, 6]):
            with self.assertRaisesRegex(RuntimeError, 'still pending'):
                self.native_save(doc)


if __name__ == '__main__':
    unittest.main()
