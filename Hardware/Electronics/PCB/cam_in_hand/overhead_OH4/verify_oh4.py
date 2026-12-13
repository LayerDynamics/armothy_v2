"""KiCad 10 OH4 connectivity regression. No physical or timing qualification."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
BASE = ROOT / "Armothy_Overhead"


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_pins(xml):
    tree = ET.parse(xml)
    parts = {c.get("ref"): c.findtext("footprint") for c in tree.findall(".//comp")}
    with (ROOT / "COMPONENTS.csv").open(newline="") as file:
        rows = [row for row in csv.DictReader(file) if not row["Reference"].startswith("OPT")]
    require(len(rows) == len(parts) == 148, "Review OH4 component population")
    require(parts == {r["Reference"]: r["Footprint"] for r in rows}, "BOM reference or footprint mismatch")
    pins = {}
    for net in tree.findall(".//net"):
        for node in net.findall("node"):
            key = node.get("ref"), node.get("pin")
            require(key not in pins, f"Duplicate terminal {key}")
            pins[key] = net.get("name"), node.get("pinfunction", "")

    def check(name, ref, pin, function=None):
        actual, label = pins[ref, str(pin)]
        require(actual == "/" + name, f"{ref}.{pin} expected {name}, found {actual}")
        if function:
            require(label == function + "_" + str(pin), f"{ref}.{pin} found {label}")

    for i, ball in enumerate("J5 H10 K6 K7 I8 I9 J9 J10".split()):
        check(f"RGB_D{i}", "U1", 80 + i + int(i >= 5), f"GPIO{39+i}")
        check(f"RGB_D{i}", "U12", ball)
    for name, pin, gpio, ball in [
        ("RGB_HREF", 89, 47, "H2"), ("RGB_PCLK", 90, 48, "I1"),
        ("RGB_PWDN", 93, 50, "D1"), ("RGB_RST", 94, 51, "E2"),
        ("RGB_VSYNC", 95, 52, "H1"), ("SCCB_SCL", 56, 27, "G10"),
        ("SCCB_SDA", 57, 28, "G11"),
    ]:
        check(name, "U1", pin, f"GPIO{gpio}")
        check(name, "U12", ball)
    check("RGB_CLK", "U1", 92, "GPIO49")
    check("RGB_CLK", "R305", 1)
    check("RGB_XCLK", "R305", 2)
    check("RGB_XCLK", "U12", "H11")
    for pin, bank, cap in [(85, 5, "C13"), (96, 6, "C14")]:
        check("V1V8", "U1", pin, f"VDD_IO_{bank}")
        check("V1V8", cap, 1)
        check("GND", cap, 2)
    for ball in ("J2", "J3", "K2", "K3"):
        check("V1V8", "U12", ball)


def main(out):
    out = out.resolve()
    require(not out.is_relative_to(ROOT), "Use an external evidence directory")
    out.mkdir(parents=True, exist_ok=True)
    board, sch, pro = (BASE.with_suffix(".kicad_" + ext) for ext in ("pcb", "sch", "pro"))
    project = json.loads(pro.read_text())
    settings = project["board"]["design_settings"]
    require(not settings["drc_exclusions"] and not project["erc"]["erc_exclusions"], "Excluded check")
    for config in [settings, project["erc"]]:
        require("ignore" not in config["rule_severities"].values(), "Ignored rule")
    for name, extra in [("saved", []), ("refilled", ["--refill-zones"])]:
        report = out / (name + ".json")
        subprocess.run(["kicad-cli", "pcb", "drc", "--schematic-parity", *extra,
                        "--exit-code-violations", "--format", "json", "-o", report, board], check=True)
        data = json.loads(report.read_text())
        require(set(data["included_severities"]) >= {"error", "warning"}, "Missing severity")
        for key in ("violations", "schematic_parity", "unconnected_items", "ignored_checks"):
            require(data[key] == [], f"{name} has {key}")
    subprocess.run(["kicad-cli", "sch", "erc", "--exit-code-violations", "-o", out / "oh4.erc", sch], check=True)
    xml = out / "oh4.xml"
    subprocess.run(["kicad-cli", "sch", "export", "netlist", "--format", "kicadxml",
                    "-o", xml, sch], check=True)
    check_pins(xml)
    for path in [board, sch, pro, ROOT / "COMPONENTS.csv"]:
        print(hashlib.sha256(path.read_bytes()).hexdigest(), path.name)
    print("OH4 CAD and RGB pin assignments passed")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("out", type=Path)
    main(parser.parse_args().out)
