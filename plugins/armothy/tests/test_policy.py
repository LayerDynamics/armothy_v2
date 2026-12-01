import json, os, sys, tempfile, unittest, uuid
from pathlib import Path
from policy import ROOT, configure_environment, within_repo
sys.path.insert(0, str(ROOT/'plugins/armothy/hooks'))
from repo_guard import evaluate
from contracts import BY_NAME
from unittest.mock import patch
from policy import configure_native_environment

class PolicyTests(unittest.TestCase):
    def setUp(self):
        configure_environment()

    def test_repo_path_accepted(self):
        self.assertEqual(within_repo('Print/STL/example.stl'), ROOT/'Print/STL/example.stl')

    def test_external_paths_rejected(self):
        for path in ['/tmp/part.stl', '/private/tmp/part.stl', '../part.stl', str(Path.home()/'part.stl')]:
            with self.subTest(path=path), self.assertRaisesRegex(ValueError, 'REPO_ONLY'):
                within_repo(path)

    def test_symlink_escape_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            link=Path(d)/'escape';link.symlink_to(Path.home(), target_is_directory=True)
            with self.assertRaises(ValueError):within_repo(link/'part.stl')

    def test_temporary_directory_is_inside_repo(self):
        with tempfile.TemporaryDirectory() as d:self.assertTrue(Path(d).resolve().is_relative_to(ROOT))

    def test_native_does_not_redirect_host_application_caches(self):
        with patch.dict(os.environ,{'TMPDIR':'/host-owned-temp/','TEMP':'/host-temp/',
                                    'XDG_CACHE_HOME':'/host-owned-cache/'}):
            configure_native_environment()
            self.assertEqual(os.environ['TMPDIR'],'/host-owned-temp/')
            self.assertEqual(os.environ['TEMP'],'/host-temp/')
            self.assertEqual(os.environ['XDG_CACHE_HOME'],'/host-owned-cache/')

    def test_native_removes_only_known_armothy_overrides(self):
        import policy
        with patch.dict(os.environ,{'TEMP':str(ROOT/'.armothy-runtime/tmp'),
                                    'XDG_CACHE_HOME':str(ROOT/'.armothy-runtime/cache'),
                                    'TMPDIR':'/host-owned-temp/'}):
            configure_native_environment()
            self.assertNotIn('TEMP',os.environ)
            self.assertNotIn('XDG_CACHE_HOME',os.environ)
            self.assertEqual(os.environ['TMPDIR'],'/host-owned-temp/')

    def test_no_raw_script_tool(self):
        self.assertNotIn('fusion_execute_script', BY_NAME)

    def test_shell_hook_wraps_command(self):
        r=evaluate({'tool_name':'Bash','tool_input':{'command':'printf hello'}})['hookSpecificOutput']
        self.assertIn('repo_run.py', r['updatedInput']['command'])
        self.assertIn('--shell', r['updatedInput']['command'])

    def test_patch_outside_repo_blocked(self):
        r=evaluate({'cwd':str(ROOT),'tool_name':'apply_patch','tool_input':{'command':'*** Begin Patch\n*** Add File: /tmp/part.txt\n+x\n*** End Patch'}})
        self.assertEqual(r['hookSpecificOutput']['permissionDecision'],'deny')

    def test_raw_native_tool_blocked(self):
        r=evaluate({'tool_name':'mcp__fusion_native__fusion_mcp_execute','tool_input':{}})
        self.assertEqual(r['hookSpecificOutput']['permissionDecision'],'deny')

    @unittest.skipUnless(os.environ.get('ARMOTHY_WRITE_SANDBOX')=='1','Requires repo_run OS sandbox')
    def test_os_blocks_external_writes(self):
        for parent in ['/tmp','/private/tmp',str(Path.home())]:
            path=Path(parent)/('armothy-denied-'+uuid.uuid4().hex)
            with self.subTest(parent=parent), self.assertRaises(PermissionError):path.write_text('must be denied')
            self.assertFalse(path.exists())

if __name__=='__main__':unittest.main(verbosity=2)
