"""Fault injection into fresh XML exports only."""
import copy
import unittest
from xml.etree import ElementTree as ET

import check_dual as dual


class DualInterfaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.boards = tuple(map(dual.export, dual.SOURCES))

    def test_design(self):
        self.assertEqual(dual.check(*self.boards), [])

    def test_retired_flex_hand_fails(self):
        old = dual.export(dual.VISION / "hand_H2_2/Armothy_Hand.kicad_sch")
        errors = dual.check(self.boards[0], old, self.boards[2])
        self.assertTrue(any(e.startswith("H3 U11 expected") for e in errors))

    def test_wrong_paths(self):
        for idx, ref, pin, destination, signal in (
            (0, "J43", "2", "USB_D-", "OH_USB_D-"),
            (0, "J42", "5", "OH_USB_RET", "OH_SHIELD"),
            (0, "U3", "2", "USB_RET", "OH_USB_RET"),
            (0, "U2", "5", "OH_VBUS_S", "VBUS_S"),
            (1, "J1", "1", "VIN5", "H3 VBUS"),
            (2, "J1", "4", "SHIELD", "OH3 missing grounds"),
            (2, "U1", "50", "USB_D_N", "OH3 USB_D_P"),
        ):
            with self.subTest(ref=ref, pin=pin, board=idx):
                boards = copy.deepcopy(self.boards)
                tree = boards[idx]
                node = tree.find(f"nets/net/node[@ref='{ref}'][@pin='{pin}']")
                origin = next(n for n in tree.findall("nets/net") if node in n)
                origin.remove(node)
                tree.find(f"nets/net[@name='/{destination}']").append(node)
                self.assertTrue(any(signal in e for e in dual.check(*boards)))

    def test_unexpected_branch(self):
        boards = copy.deepcopy(self.boards)
        net = boards[0].find("nets/net[@name='/OH_USB_D+']")
        ET.SubElement(net, "node", ref="TP999", pin="1")
        self.assertIn("OH_USB_D+ terminal mismatch ['TP999.1']", dual.check(*boards))

    def test_missing_protection(self):
        boards = copy.deepcopy(self.boards)
        parts = boards[0].find("components")
        parts.remove(parts.find("comp[@ref='U3']"))
        self.assertTrue(any(e.startswith("U3 expected") for e in dual.check(*boards)))

    def test_legacy_carrier_fails(self):
        old = dual.export(dual.HERE / "armothy_carrier_vis_b.kicad_sch")
        self.assertTrue(dual.check_interfaces.check(old))
        self.assertTrue(any("OH_USB_D-" in e for e in dual.check(old, *self.boards[1:])))


if __name__ == "__main__":
    unittest.main()
