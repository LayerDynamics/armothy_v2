"""Validate the split vision schematic interfaces. No copper or cable checks."""
from pathlib import Path
import subprocess
import tempfile
from xml.etree import ElementTree as ET

import check_interfaces

HERE = Path(__file__).resolve().parent
VISION = HERE.parent / "cam_in_hand"
SOURCES = (
    HERE / "seven_axis/armothy_carrier_vis_b.kicad_sch",
    VISION / "hand_H3/Armothy_Hand.kicad_sch",
    VISION / "overhead_OV9281_M12/Armothy_Overhead.kicad_sch",
)


def export(source):
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "nets.xml"
        subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format",
                        "kicadxml", "-o", str(out), str(source)], check=True)
        return ET.parse(out)


def inspect(tree, parts, required, ground=()):
    errors = []
    seen = set()
    nets = {}
    for net in tree.findall("nets/net"):
        name = net.attrib["name"]
        pins = [n.attrib["ref"] + "." + n.attrib["pin"] for n in net.findall("node")]
        if name in nets or seen.intersection(pins) or len(set(pins)) != len(pins):
            errors.append(f"duplicate net or terminal on {name}")
        seen.update(pins)
        nets[name] = set(pins)
    for ref, spec in parts.items():
        found = [(c.findtext("value"), c.findtext("footprint"))
                 for c in tree.findall(f"components/comp[@ref='{ref}']")]
        if found != [spec]:
            errors.append(f"{ref} expected {spec}, found {found}")
    for name, pins in required.items():
        delta = set(pins) ^ nets.get("/" + name, set())
        if delta:
            errors.append(f"{name} terminal mismatch {sorted(delta)}")
    missing = set(ground) - nets.get("/GND", set())
    if missing:
        errors.append(f"missing grounds {sorted(missing)}")
    return errors


def check(carrier, hand, overhead):
    errors = check_interfaces.check(carrier)
    # The retired flex design shares J1/J2, so pin matching alone misses it.
    errors.extend('H3 '+issue for issue in inspect(hand, {
        "U11": ("OV09281-H64A", "ArmothyVision:OV09281-H64A_64CSP"),
        "U40": ("VL53L9CX", "ArmothyVision:VL53L9CX"),
        "U30": ("MLX90640ESF-BAB-000-TU", "ArmothyVision:Melexis_TO-39-4_MLX90640_BAB"),
    }, {}))
    ports = {}
    routes = {}
    socket = "Connector_Armothy:JST_SH_SM05B-SRSS-TB_1x05_Horizontal_P1.00mm_1MP"
    for prefix, host, device, clamp, names in (
        ("", "J37", "J38", "U2", ("USB_HOST", "USB_WRIST")),
        ("OH_", "J42", "J43", "U3", ("HOST_USB_OH3", "OVERHEAD_USB")),
    ):
        ports[host], ports[device] = (names[0], socket), (names[1], socket)
        ports[clamp] = ("USBLC6-2SC6", "Package_TO_SOT_SMD:SOT-23-6")
        for pin, (signal, protection) in enumerate((
            ("VBUS_S", (5,)), ("USB_D-", (1, 6)), ("USB_D+", (3, 4)),
            ("USB_RET", (2,)), ("SHIELD", ()),
        ), 1):
            routes[prefix + signal] = [f"{host}.{pin}", f"{device}.{pin}"] + [
                f"{clamp}.{p}" for p in protection]
    errors.extend(inspect(carrier, ports, routes))
    for label, board in (("H3", hand), ("OH3", overhead)):
        issues = inspect(board, {
            "J1": ("SM05B-SRSS-TB", "Connector_JST:JST_SH_SM05B-SRSS-TB_1x05-1MP_P1.00mm_Horizontal"),
            "J2": ("B2B-PH-K", "Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical"),
            "U1": ("ESP32-P4NRW32X", "ArmothyVision:P4X_QFN104"),
            "R11": ("47k", "Resistor_SMD:R_0402_1005Metric"),
            "R12": ("68k", "Resistor_SMD:R_0402_1005Metric"),
        }, {
            "USB_D_N": ("J1.2", "U1.49"), "USB_D_P": ("J1.3", "U1.50"),
            "VBUS": ("J1.1", "R11.1"), "VBUS_DET": ("R11.2", "R12.1", "U1.7"),
            "SHIELD": ("C46.1", "J1.5", "J1.MP", "R24.1"),
            "VIN5": ("C1.1", "J2.1", "U3.1", "U3.4"),
        }, ("J1.4", "J2.2", "R12.2", "C46.2", "R24.2"))
        errors.extend(f"{label} {issue}" for issue in issues)
    return errors


if __name__ == "__main__":
    failures = check(*map(export, SOURCES))
    for failure in failures:
        print(failure)
    print(f"{len(failures)} schematic discrepancies. Hardware qualification remains open.")
    raise SystemExit(int(bool(failures)))
