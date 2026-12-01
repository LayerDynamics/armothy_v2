import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import toolkit_install as installer
from toolkit_inventory import REPOSITORIES,native_entries,thread_sources
from policy import ROOT,diagnostic_path


class InstallationTests(unittest.TestCase):
    def test_inventory_covers_all_requested_tools_and_entrypoints(self):
        self.assertEqual(len(REPOSITORIES),14)
        self.assertEqual(len(native_entries()),12)
        self.assertEqual(len(thread_sources()),9)
        for row in native_entries():self.assertTrue(Path(row['source']).is_dir())

    def test_registration_repeat_restore_and_changed_file_refusal(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);source=base/'source.xml';target=base/'installed.xml';state=base/'state.json'
            source.write_text('new');target.write_text('original')
            plan=[{'kind':'copy','source':str(source),'destination':str(target)}]
            with patch.object(installer,'source_revision',return_value='revision'),patch.object(installer,'active_app',return_value=ROOT):
                first=installer.register(plan,state);self.assertEqual(target.read_text(),'new')
                second=installer.register(plan,state);self.assertEqual(first,second)
                target.write_text('user edit')
                with self.assertRaisesRegex(RuntimeError,'changed destination'):installer.uninstall(state)
                self.assertEqual(target.read_text(),'user edit')
                target.write_text('new');installer.uninstall(state)
                self.assertEqual(target.read_text(),'original')

    def test_failed_transaction_restores_prior_file(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);source=base/'source.xml';source.write_text('new')
            target=base/'first.xml';target.write_text('original')
            plan=[{'kind':'copy','source':str(source),'destination':str(target)},
                  {'kind':'copy','source':str(base/'missing.xml'),'destination':str(base/'second.xml')}]
            with self.assertRaises(FileNotFoundError):installer.register(plan,base/'state.json')
            self.assertEqual(target.read_text(),'original')
            self.assertFalse((base/'state.json').exists())

    def test_unrelated_directory_and_parent_symlink_refused(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);source=base/'source';source.write_text('new');directory=base/'existing';directory.mkdir()
            with self.assertRaisesRegex(RuntimeError,'unrelated directory'):
                installer.register([{'kind':'copy','source':str(source),'destination':str(directory)}],base/'state.json')
            linked=base/'linked';linked.symlink_to(base,target_is_directory=True)
            plan=[{'destination':str(linked/'file')}]
            with self.assertRaisesRegex(ValueError,'redirected'):installer.allowed_destination(linked/'file',plan)

    def test_evidence_path_escape_refused(self):
        with self.assertRaises(ValueError):diagnostic_path('../outside')

    def test_fusion_update_and_missing_dependency_are_reported(self):
        state={'files':[],'fusion_app':'old-build','dependencies':{'stlToSolid':{'python':'/missing/armothy-fixture-python'}}}
        with patch.object(installer,'active_app',return_value=ROOT):
            errors=installer.verification_errors(state)
        self.assertTrue(any('Fusion version changed' in e for e in errors))
        self.assertTrue(any('interpreter is missing' in e for e in errors))

    def test_helper_source_drift_is_detected(self):
        with tempfile.TemporaryDirectory() as d:
            helper=Path(d)/'helper.py';helper.write_text('original helper')
            state={'files':[],'fusion_app':str(ROOT),'native_entries':[
                {'name':'fixture','stage':d,'installed_sources':{'helper.py':installer.hash_file(helper)}}]}
            with patch.object(installer,'active_app',return_value=ROOT):
                self.assertEqual(installer.verification_errors(state),[])
                helper.write_text('outside edit')
                self.assertTrue(any('helper.py' in e for e in installer.verification_errors(state)))

    def test_repeat_staging_preserves_outputs_and_backs_up_source_conflicts(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);source=base/'source';stage=base/'installed';source.mkdir();stage.mkdir()
            (source/'CycloidalGear.py').write_text('upstream source')
            (source/'CycloidalGear.manifest').write_text('{}')
            (stage/'CycloidalGear.py').write_text('user source change')
            (stage/'user-comparison.png').write_bytes(b'user output')
            state=base/'state.json';state.write_text(json.dumps({'native_entries':[
                {'name':'CycloidalGear','installed_sources':{'CycloidalGear.py':'previous managed hash'}}]}))
            entry={'name':'CycloidalGear','repository':'cycloidal-gears','kind':'script',
                   'source':str(source),'stage':str(stage)}
            with patch.object(installer,'STATE',state),patch.object(installer,'native_entries',return_value=[entry]):
                rows=installer.stage_native()
            self.assertEqual((stage/'user-comparison.png').read_bytes(),b'user output')
            self.assertEqual((stage/'CycloidalGear.py').read_text(),'upstream source')
            backups=rows[0]['source_conflict_backups']
            self.assertEqual(len(backups),1)
            self.assertEqual(Path(backups[0]['backup']).read_text(),'user source change')

    def test_failure_after_replacement_begins_restores_current_file(self):
        with tempfile.TemporaryDirectory() as d:
            base=Path(d);source=base/'source.xml';target=base/'target.xml'
            source.write_text('new');target.write_text('original')
            real=installer.shutil.copy2
            def copy(a,b,*args,**kwargs):
                if Path(a)==source:raise OSError('injected copy failure after backup and unlink')
                return real(a,b,*args,**kwargs)
            with patch.object(installer.shutil,'copy2',side_effect=copy):
                with self.assertRaises(OSError):installer.register([{'kind':'copy','source':str(source),'destination':str(target)}],base/'state.json')
            self.assertEqual(target.read_text(),'original')

if __name__=='__main__':unittest.main()
