#!/usr/bin/env python3
"""Regression tests for Armothy Carrier PCB JLCPCB CPL geometric centering."""
from __future__ import annotations

import sys
from dataclasses import replace
import contextlib
import io
from unittest.mock import patch
import unittest
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT / "tools" / "pcb"))

import generate_jlcpcb_cpl as gen  # noqa: E402


class TestJlcpcbCpl(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.footprints, cls.board_bounds = gen.parse_board_geometry(gen.DEFAULT_PCB)
        cls.bom_designators = gen.load_bom_designators(gen.DEFAULT_BOM)
        cls.expected_rows = gen.compute_cpl_rows(cls.footprints, cls.bom_designators, cls.board_bounds)
        cls.expected_map = {r.designator: r for r in cls.expected_rows}

    def test_exact_bom_parity_82_parts(self) -> None:
        self.assertEqual(len(self.bom_designators), 82)
        self.assertEqual(len(self.expected_rows), 82)
        self.assertEqual(set(self.expected_map), set(self.bom_designators))

    def test_key_tht_centers_match_true_geometry(self) -> None:
        # J5 (IDC 2x20): Pin-1 was (46.50, -47.00); true pad center is (47.77, -71.13)
        self.assertAlmostEqual(self.expected_map["J5"].mid_x, 47.7700, places=4)
        self.assertAlmostEqual(self.expected_map["J5"].mid_y, -71.1300, places=4)

        # U1A, U1B (1x19 ESP32 headers, rot=180): Pin-1 Y was -80.50; true pad center Y is -57.64
        self.assertAlmostEqual(self.expected_map["U1A"].mid_x, 80.9000, places=4)
        self.assertAlmostEqual(self.expected_map["U1A"].mid_y, -57.6400, places=4)
        self.assertAlmostEqual(self.expected_map["U1B"].mid_x, 55.5000, places=4)
        self.assertAlmostEqual(self.expected_map["U1B"].mid_y, -57.6400, places=4)

        # J12 (6P JST-XH): Pin-1 X=57.50 -> center X=63.75 (+6.25 mm)
        self.assertAlmostEqual(self.expected_map["J12"].mid_x, 63.7500, places=4)

        # J13, J14 (5P JST-XH): +5.00 mm
        self.assertAlmostEqual(self.expected_map["J13"].mid_x, 92.0000, places=4)
        self.assertAlmostEqual(self.expected_map["J14"].mid_x, 108.6000, places=4)

        # J6 (4P JST-XH): +3.75 mm
        self.assertAlmostEqual(self.expected_map["J6"].mid_x, 90.7500, places=4)

        # J1 (2P 5.08mm screw terminal, rot=180): Pin-1 X=92.80 -> center X=90.26 (-2.54 mm)
        self.assertAlmostEqual(self.expected_map["J1"].mid_x, 90.2600, places=4)

        # J15 (3P JST-XH): +2.50 mm
        self.assertAlmostEqual(self.expected_map["J15"].mid_x, 47.5000, places=4)

        # C1 (100uF radial electrolytic): +1.75 mm
        self.assertAlmostEqual(self.expected_map["C1"].mid_x, 89.7500, places=4)

        # J27 (2P JST-XH): +1.25 mm
        self.assertAlmostEqual(self.expected_map["J27"].mid_x, 130.5500, places=4)

        # A1L/A1R (Pololu split 1x8 headers) unchanged
        self.assertAlmostEqual(self.expected_map["A1L"].mid_x, 85.2000, places=4)
        self.assertAlmostEqual(self.expected_map["A1L"].mid_y, -56.3900, places=4)
        self.assertAlmostEqual(self.expected_map["A1R"].mid_x, 97.9000, places=4)
        self.assertAlmostEqual(self.expected_map["A1R"].mid_y, -56.3900, places=4)

    def test_bottom_layer_is_rejected_instead_of_emitting_unmirrored_placement(self) -> None:
        footprint = replace(self.footprints["D1"], layer="B.Cu")
        with self.assertRaisesRegex(NotImplementedError, "bottom-side CPL"):
            gen.compute_cpl_rows({"D1": footprint}, ["D1"], self.board_bounds)

    def test_cli_count_uses_actual_bom_size(self) -> None:
        output = io.StringIO()
        with patch.object(sys, 'argv', ['generate_jlcpcb_cpl.py', '--check']), \
             patch.object(gen, 'load_bom_designators', return_value=['D1']), \
             patch.object(gen, 'validate_cpl_file', return_value=[]), \
             contextlib.redirect_stdout(output):
            self.assertEqual(gen.main(), 0)
        self.assertIn('PASS: 1/1 placements', output.getvalue())
        self.assertNotIn('/82', output.getvalue())

    def test_committed_cpl_matches_true_centers(self) -> None:
        errors = gen.validate_cpl_file(self.expected_rows, gen.DEFAULT_CPL)
        self.assertEqual(errors, [], "\n".join(errors))


if __name__ == "__main__":
    unittest.main()
