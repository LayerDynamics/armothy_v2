"""Exercise the deployment CLI with real local rsync and a non-network SSH stub."""
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location('deploy_inputs', ROOT / 'tools/check_deploy_inputs.py')
inputs = importlib.util.module_from_spec(spec)
spec.loader.exec_module(inputs)


class DeployTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.base = Path(self.tmp.name)
        self.repo = self.base / 'repo'
        self.dest = self.base / 'remote'
        self.bin = self.base / 'bin'
        self.bin.mkdir()
        self.dest.mkdir()
        (self.repo / 'tools').mkdir(parents=True)
        for name in ('deploy-pi.sh', 'check_deploy_inputs.py', 'setup-pi5.sh'):
            shutil.copy2(ROOT / 'tools' / name, self.repo / 'tools' / name)
        for name in ('src/App.tsx', 'package.json', 'index.html', 'dist/assets/app.js'):
            p = self.repo / 'Control/web-portal/frontend' / name
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text('{}')
        index = self.repo / 'Control/web-portal/frontend/dist/index.html'
        index.write_text('<script src="/assets/app.js"></script>')
        for p in (self.repo / 'Control/web-portal/frontend').rglob('*'):
            if p.is_file():
                os.utime(p, (2000, 2000) if 'dist' in p.parts else (1000, 1000))
        for name in ('requirements.txt', 'requirements-pi5.txt'):
            p = self.repo / 'Control/web-portal/backend' / name
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text('existing-dependency>=1\n')
        self.log = self.base / 'ssh.jsonl'
        (self.bin / 'ssh').write_text('''#!/usr/bin/env python3
import json,os,sys
from pathlib import Path
body=sys.stdin.read() if 'bash -s' in sys.argv[-1] else ''
with Path(os.environ['SSH_LOG']).open('a') as f:f.write(json.dumps({'args':sys.argv[1:],'body':body})+'\\n')
if body and os.environ.get('FAIL_REMOTE_BODY'):raise SystemExit(1)
''')
        real_rsync = shutil.which('rsync')
        (self.bin / 'rsync').write_text('''#!/usr/bin/env python3
import os,subprocess,sys
args=[];skip=False
for arg in sys.argv[1:]:
 if skip:skip=False;continue
 if arg=='-e':skip=True;continue
 if arg.startswith(('--rsync-path=','--chown=')):continue
 args.append(arg)
args[-1]=os.environ['LOCAL_DEST']+'/'
raise SystemExit(subprocess.call([os.environ['REAL_RSYNC'],*args]))
''')
        for p in self.bin.iterdir():
            p.chmod(0o755)
        self.env = {**os.environ, 'PATH': str(self.bin) + os.pathsep + os.environ['PATH'],
                    'SSH_LOG': str(self.log), 'LOCAL_DEST': str(self.dest), 'REAL_RSYNC': real_rsync,
                    'ARMOTHY_PI_HOST': 'tester@host', 'ARMOTHY_PI_ROOT': '/opt/armothy/'}

    def run_cli(self, *args, **env):
        return subprocess.run(['bash', str(self.repo / 'tools/deploy-pi.sh'), *args],
                              env={**self.env, **env}, capture_output=True, text=True)

    def test_local_check_passes_without_ssh(self):
        result = self.run_cli('--check-local')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertFalse(self.log.exists())

    def test_stale_frontend_fails_before_ssh(self):
        os.utime(self.repo / 'Control/web-portal/frontend/src/App.tsx', (3000, 3000))
        result = self.run_cli('--check')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('older than', result.stderr)
        self.assertFalse(self.log.exists())

    def test_missing_built_asset_fails_before_ssh(self):
        (self.repo / 'Control/web-portal/frontend/dist/assets/app.js').unlink()
        self.assertNotEqual(self.run_cli('--check').returncode, 0)
        self.assertFalse(self.log.exists())

    def test_remote_root_rejected_before_ssh(self):
        for root in ('/', '/opt/../etc', '/opt/./armothy', '/opt//armothy', '/opt/a\'b', '/opt/a;id', 'relative'):
            with self.subTest(root=root):
                result = self.run_cli('--check', ARMOTHY_PI_ROOT=root)
                self.assertEqual(result.returncode, 2)
        self.assertFalse(self.log.exists())

    def test_real_rsync_excludes_dev_content_deletes_obsolete_and_preserves_data(self):
        for name in ('tools/foreign.py', 'Hardware/board.bin', 'ToolsTodo.md', 'Todo.md', 'CADCritical.md',
                     'Control/web-portal/backend/data/source.json', 'Control/app.py'):
            path = self.repo / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('source')
        for name in ('obsolete.py', 'Control/web-portal/backend/data/keep.json', '.venv/keep'):
            path = self.dest / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text('preserved')
        result = self.run_cli('--apply')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertFalse((self.dest / 'obsolete.py').exists())
        for name in ('tools', 'Hardware', 'ToolsTodo.md', 'Todo.md', 'CADCritical.md'):
            self.assertFalse((self.dest / name).exists(), name)
        self.assertTrue((self.dest / 'Control/app.py').is_file())
        self.assertTrue((self.dest / '.venv/keep').is_file())
        self.assertEqual((self.dest / 'Control/web-portal/backend/data/keep.json').read_text(), 'preserved')
        calls = [json.loads(line) for line in self.log.read_text().splitlines()]
        body = calls[-1]['body']
        self.assertIn('pip check', body)
        self.assertIn('requirements-pi5.txt', body)
        self.assertIn('systemctl restart armothy-portal.service', body)
        self.assertIn('/api/health', body)

    def test_remote_dependency_or_restart_failure_fails_deploy(self):
        result = self.run_cli('--apply', FAIL_REMOTE_BODY='1')
        self.assertNotEqual(result.returncode, 0)

    def test_setup_is_streamed_without_deploying_tools(self):
        result = self.run_cli('--apply', '--setup')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        calls = [json.loads(line) for line in self.log.read_text().splitlines()]
        self.assertIn('ARMOTHY_ROOT=', calls[-1]['args'][-1])
        self.assertEqual(calls[-1]['body'], (self.repo / 'tools/setup-pi5.sh').read_text())
        self.assertFalse((self.dest / 'tools').exists())


if __name__ == '__main__':
    unittest.main()
