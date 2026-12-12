"""Recheck the hand design with KiCad's bundled Python and kicad-cli on PATH."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess

import wx
import pcbnew as pcb


def verify_power_and_reference(b):
    """Check drawn geometry only. Return-current density requires a field solution."""
    tracks = list(b.GetTracks())
    ground = [
        list(t.GetPosition())
        for t in tracks
        if t.GetClass() == "PCB_VIA" and t.GetNetname() == "/GND"
    ]
    for name, width, side, limit in [
        # Two additional rear branches increase total copper length. Bound the
        # remaining pin escapes and require both feeds independently below.
        ("/HP_CORE", 0.2, None, 114),
        ("/V1V8", 0.254, None, 169),
        ("/V3V3", 0.254, None, 348),
        ("/MAIN_SW", 0.55, "B.Cu", 2.63),
        ("/HP_SW", 0.55, "F.Cu", 2.68),
    ]:
        items = [t for t in tracks if t.GetNetname() == name]
        lines = [t for t in items if t.GetClass() == "PCB_TRACK"]
        length = sum(t.GetLength() for t in lines) / 1e6
        if (
            not lines
            or min(t.GetWidth() for t in lines) < round(width * 1e6)
            or length > limit
        ):
            raise ValueError(name + " width or length")
        if side and (
            len(items) != len(lines)
            or any(b.GetLayerName(t.GetLayer()) != side for t in lines)
        ):
            raise ValueError(name + " layer transition")
        print(
            name,
            round(length, 4),
            "mm total, minimum width",
            min(t.GetWidth() for t in lines) / 1e6,
        )
    core = [
        t
        for t in tracks
        if t.GetNetname() == "/HP_CORE" and t.GetClass() == "PCB_TRACK"
    ]
    narrow = [t for t in core if t.GetWidth() < 508000]
    if sum(t.GetLength() for t in narrow) > 3283000:
        raise ValueError("Core escape length increased")
    pins = [
        list(b.FindFootprintByReference("U1").FindPadByNumber(pin).GetPosition())
        for pin in ("26", "54", "76", "91")
    ]
    for t in narrow:
        if b.GetLayerName(t.GetLayer()) != "F.Cu" or not any(
            max(math.dist(list(pt), pin) for pt in (t.GetStart(), t.GetEnd())) < 1000000
            for pin in pins
        ):
            raise ValueError("Core restriction outside a local U1 escape")
    for upper in (True, False):
        feed = sum(
            t.GetLength()
            for t in core
            if t.GetWidth() >= 850000
            and b.GetLayerName(t.GetLayer()) == "B.Cu"
            and (t.GetStart().y < 107500000) == upper
        )
        if feed < 18000000:
            raise ValueError("Missing rear core feed")

    # H2.2 pin 26 feed and C20 return, in KiCad board coordinates.
    def require_branch(net, layer, width, points):
        edges = {
            frozenset((tuple(t.GetStart()), tuple(t.GetEnd())))
            for t in tracks
            if t.GetClass() == "PCB_TRACK"
            and t.GetNetname() == net
            and b.GetLayerName(t.GetLayer()) == layer
            and t.GetWidth() >= width
        }
        for a, c in zip(points, points[1:]):
            if frozenset((a, c)) not in edges:
                raise ValueError(("Review U1.26 branch", net, layer, a, c))

    require_branch(
        "/HP_CORE", "In2.Cu", 950000, [(115175000, 109433700), (111750000, 112858700)]
    )
    require_branch(
        "/HP_CORE", "In2.Cu", 1310000, [(111450000, 114360000), (111450000, 118350000)]
    )
    require_branch(
        "/HP_CORE",
        "B.Cu",
        600000,
        [
            (111298900, 119186000),
            (111298900, 118941100),
            (111640000, 118600000),
            (111640000, 117230000),
            (111770000, 117100000),
        ],
    )
    via = (113650000, 117700000)
    if list(via) not in ground:
        raise ValueError("C20 ground stitch missing")
    require_branch(
        "/GND", "B.Cu", 480000, [(112730000, 117100000), (113050000, 117100000), via]
    )
    require_branch("/GND", "F.Cu", 480000, [(112300000, 117700000), via])
    planes = {
        b.GetLayerName(z.GetLayer()): z.GetFilledPolysList(z.GetLayer())
        for z in b.Zones()
    }
    for net in [
        "/CSI_CK_N",
        "/CSI_CK_P",
        "/CSI_D1_P",
        "/CSI_D1_N",
        "/CSI_D0_N",
        "/CSI_D0_P",
        "/USB_D_P",
        "/USB_D_N",
    ]:
        ts = [t for t in b.GetTracks() if t.GetNetname() == net]
        vs = [list(t.GetPosition()) for t in ts if t.GetClass() == "PCB_VIA"]
        missing = []
        transitions = 0
        for t in ts:
            if t.GetClass() != "PCB_TRACK":
                continue
            a = list(t.GetStart())
            c = list(t.GetEnd())
            n = math.ceil(math.dist(a, c) / 10000)
            signal_layer = b.GetLayerName(t.GetLayer())
            plane = planes["In1.Cu" if signal_layer in ["F.Cu", "In2.Cu"] else "In4.Cu"]
            for i in range(n + 1):
                for side in (-1, 0, 1):
                    delta = [a[1] - c[1], c[0] - a[0]]
                    p = [
                        round(
                            x
                            + (y - x) * i / n
                            + side * d * t.GetWidth() / 2 / math.dist(a, c)
                        )
                        for x, y, d in zip(a, c, delta)
                    ]
                    if not plane.Contains(pcb.VECTOR2I(*p)):
                        # Own antipad and fill rounding are separate transition features.
                        if min(math.dist(p, v) for v in vs) <= 450000:
                            transitions += 1
                        else:
                            missing.append(
                                [signal_layer, *[round(u / 1e6, 3) for u in p]]
                            )
        worst = max(min(math.dist(v, g) for g in ground) for v in vs) / 1e6
        print(
            net,
            "max nearest ground via mm",
            round(worst, 4),
            "transition void samples",
            transitions,
            "other void samples",
            len(missing),
        )
        if missing or worst > (1.61 if net.startswith("/CSI") else 0.71):
            raise ValueError((net, worst, missing[:3]))


def check(project, output):
    board = project / "Armothy_Hand.kicad_pcb"
    output.mkdir(parents=True, exist_ok=False)
    config = json.loads(board.with_suffix(".kicad_pro").read_text())
    for section in (config["board"]["design_settings"], config["erc"]):
        if any(section.get(key) for key in ("drc_exclusions", "erc_exclusions")):
            raise ValueError("Excluded checks")
        if "ignore" in section["rule_severities"].values():
            raise ValueError("Ignored checks")
    for kind, mode in [("sch", "erc"), ("pcb", "saved"), ("pcb", "fresh")]:
        args = [
            "kicad-cli",
            kind,
            "erc" if kind == "sch" else "drc",
            "--severity-all",
            "--exit-code-violations",
            "-o",
            str(output / (mode + ".rpt")),
        ]
        if kind == "pcb":
            args.extend(["--schematic-parity", "--all-track-errors"])
        if mode == "fresh":
            args.append("--refill-zones")
        subprocess.run(args + [str(board.with_suffix(".kicad_" + kind))], check=True)

    _app = wx.GetApp() or wx.App(False)
    b = pcb.LoadBoard(str(board))
    refs = {f.GetReference(): f for f in b.GetFootprints()}
    with (project / "COMPONENTS.csv").open() as schedule:
        items = list(csv.DictReader(schedule))
    if (
        len(refs) != 119
        or len(items) != 120
        or {x["Reference"] for x in items} != set(refs) | {"Mate-J4"}
    ):
        raise ValueError("Hand component schedule changed")
    for item in items:
        if item["Reference"] in refs:
            fp = refs[item["Reference"]]
            if (
                fp.GetValue() != item["Value"]
                or fp.GetFPIDAsString() != item["Footprint"]
            ):
                raise ValueError(item["Reference"])
    print("SHA256", hashlib.sha256(board.read_bytes()).hexdigest())
    signal_lengths = {}
    for pair in ["USB_D", "CSI_D0", "CSI_D1", "CSI_CK", "XTAL"]:
        for side in "PN":
            name = "/" + pair + "_" + side
            tracks = [t for t in b.GetTracks() if t.GetNetname() == name]
            vias = [t for t in tracks if t.GetClass() == "PCB_VIA"]
            length = (
                sum(t.GetLength() for t in tracks if t.GetClass() == "PCB_TRACK") / 1e6
            )
            if length == 0 or len(vias) != {"XTAL": 0, "USB_D": 1}.get(pair, 2):
                raise ValueError(name)
            signal_lengths[name] = length
            print(name, round(length, 4), "mm planar", len(vias), "vias")
    for pair in ["USB_D", "CSI"]:
        lengths = [v for k, v in signal_lengths.items() if k.startswith("/" + pair)]
        print(pair, "spread mm", round(max(lengths) - min(lengths), 5))
        # Regression envelope for drawn lengths on H2, not a fabrication specification.
        if max(lengths) - min(lengths) > (0.005 if pair == "USB_D" else 0.04):
            raise ValueError(pair + " length spread exceeds H2 regression envelope")
    if b.GetCopperLayerCount() != 6 or b.GetAreaCount() != 2:
        raise ValueError("Review layer and plane changes")
    if {
        (b.GetArea(i).GetNetname(), b.GetLayerName(b.GetArea(i).GetLayer()))
        for i in range(2)
    } != {("/GND", "In1.Cu"), ("/GND", "In4.Cu")}:
        raise ValueError("Review ground plane assignment")
    for pin, cap, limit in [
        (41, "C38", 2),
        (41, "C37", 3),
        (51, "C40", 2),
        (51, "C43", 3),
        (75, "C29", 3),
        (77, "C44", 3),
    ]:
        a = refs["U1"].FindPadByNumber(str(pin))
        c = refs[cap].FindPadByNumber("1")
        d = math.dist(list(a.GetPosition()), list(c.GetPosition())) / 1e6
        print("U1", pin, cap, round(d, 4), "mm pad centers")
        if a.GetNetname() != c.GetNetname() or d > limit:
            raise ValueError(cap + " supply net or distance")
    if project.name == "hand_H2_2" or any(
        isinstance(item, pcb.PCB_TEXT) and item.GetText().split() == ["ARMOTHY", "H2.2"]
        for item in b.GetDrawings()
    ):
        verify_power_and_reference(b)
    print(
        "CAD regression only. Impedance, loop inductance and hardware behavior require separate verification."
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("project", type=Path)
    parser.add_argument("new_output_directory", type=Path)
    args = parser.parse_args()
    check(args.project, args.new_output_directory)
