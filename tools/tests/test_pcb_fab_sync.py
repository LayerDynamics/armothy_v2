"""Fabrication regeneration must reject stale assembly inputs before replacing outputs."""
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch
import subprocess

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'pcb'))
import rebuild_pcb_media as rebuild


class FabSyncTests(unittest.TestCase):
    def test_cpl_failure_preserves_existing_gerbers(self):
        with TemporaryDirectory() as directory:
            fab = Path(directory)
            gerbers = fab / 'gerbers'
            gerbers.mkdir()
            old = gerbers / 'old.gbr'
            old.write_bytes(b'existing gerber')
            archive = fab / 'armothy_carrier_gerbers.zip'
            archive.write_bytes(b'existing archive')
            with patch.object(rebuild, 'FAB_DIR', fab), patch.object(rebuild.subprocess, 'run', side_effect=subprocess.CalledProcessError(1, ['cpl', '--check'])) as run:
                with self.assertRaises(subprocess.CalledProcessError):
                    rebuild.export_step_and_gerbers()
            self.assertEqual(old.read_bytes(), b'existing gerber')
            self.assertEqual(archive.read_bytes(), b'existing archive')
            argv = run.call_args.args[0]
            self.assertIn('--check', argv)
            self.assertIn(str(rebuild.PCB_PATH), argv)
            self.assertIn(str(fab / 'armothy_carrier_jlcpcb_bom.csv'), argv)
            self.assertEqual(run.call_count, 1)


if __name__ == '__main__':
    unittest.main()
