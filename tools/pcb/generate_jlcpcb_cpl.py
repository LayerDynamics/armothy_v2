#!/usr/bin/env python3
"""Generate and verify JLCPCB CPL (Component Placement List) with true pad-array geometric centers.

KiCad's native position export (kicad-cli pcb export pos) writes each footprint's local origin.
Per KiCad Library Convention (KLC F6.2), SMD footprints place their origin at the body center,
whereas THT footprints place their origin at Pin 1. JLCPCB assembly expects the geometric
pad-array midpoint (Mid X, Mid Y) for every part.

This script parses the read-only `.kicad_pcb` S-expression directly, computes the exact
soldered-pad bounding-box center for every component in `armothy_carrier_jlcpcb_bom.csv`
(including splitting Pololu A4988 footprints A1..A6 into A1L..A6R 1x8 headers), transforms
to Gerber/JLCPCB coordinates (X, -Y), and writes or validates `armothy_carrier_jlcpcb_cpl.csv`.

Usage:
    .armothy-runtime/venv/bin/python tools/pcb/generate_jlcpcb_cpl.py
    .armothy-runtime/venv/bin/python tools/pcb/generate_jlcpcb_cpl.py --check
    .armothy-runtime/venv/bin/python tools/pcb/generate_jlcpcb_cpl.py --render-overlay out.png
"""
from __future__ import annotations

import argparse
import csv
import math
import re
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[2]
PCB_DIR = REPO_ROOT / "Hardware" / "Electronics" / "PCB" / "armothy_carrier"
DEFAULT_PCB = PCB_DIR / "armothy_carrier.kicad_pcb"
DEFAULT_BOM = PCB_DIR / "fab" / "armothy_carrier_jlcpcb_bom.csv"
DEFAULT_CPL = PCB_DIR / "fab" / "armothy_carrier_jlcpcb_cpl.csv"

TOLERANCE_MM = 1e-3


@dataclass(frozen=True)
class PadInfo:
    number: str
    pad_type: str
    local_x: float
    local_y: float
    board_x: float
    board_y: float


@dataclass(frozen=True)
class FootprintInfo:
    ref: str
    lib_id: str
    layer: str
    x: float
    y: float
    rot: float
    pads: tuple[PadInfo, ...]


@dataclass(frozen=True)
class CplRow:
    designator: str
    mid_x: float
    mid_y: float
    layer: str
    rotation: float


def _tokenize_sexp(text: str):
    token_re = re.compile(r'\s*(?:(\()|(\))|"((?:[^"\\]|\\.)*)"|([^\s()"]+))')
    pos = 0
    n = len(text)
    while pos < n:
        m = token_re.match(text, pos)
        if not m:
            break
        pos = m.end()
        if m.group(1):
            yield "("
        elif m.group(2):
            yield ")"
        elif m.group(3) is not None:
            yield ("STR", m.group(3))
        else:
            yield m.group(4)


def parse_sexp(text: str) -> list[Any]:
    stack: list[list[Any]] = [[]]
    for tok in _tokenize_sexp(text):
        if tok == "(":
            lst: list[Any] = []
            stack[-1].append(lst)
            stack.append(lst)
        elif tok == ")":
            stack.pop()
        else:
            stack[-1].append(tok[1] if isinstance(tok, tuple) else tok)
    return stack[0][0]


def _find_children(node: list[Any], tag: str) -> list[list[Any]]:
    return [c for c in node[1:] if isinstance(c, list) and c and c[0] == tag]


def _find_child(node: list[Any], tag: str) -> list[Any] | None:
    for c in node[1:]:
        if isinstance(c, list) and c and c[0] == tag:
            return c
    return None


def local_to_board(fx: float, fy: float, frot_deg: float, lx: float, ly: float) -> tuple[float, float]:
    """Transform footprint-local (lx, ly) into KiCad board coordinates (Y-down)."""
    rad = math.radians(frot_deg)
    c = math.cos(rad)
    s = math.sin(rad)
    bx = fx + lx * c + ly * s
    by = fy - lx * s + ly * c
    return bx, by


def parse_board_geometry(pcb_path: Path) -> tuple[dict[str, FootprintInfo], tuple[float, float, float, float]]:
    """Parse all footprints and the Edge.Cuts bounding box (min_x, max_x, min_y, max_y) in KiCad coords."""
    tree = parse_sexp(pcb_path.read_text(encoding="utf-8"))

    edge_xs: list[float] = []
    edge_ys: list[float] = []
    for tag in ("gr_line", "gr_rect", "gr_arc"):
        for g in _find_children(tree, tag):
            layer = _find_child(g, "layer")
            if layer and len(layer) >= 2 and layer[1] == "Edge.Cuts":
                for key in ("start", "end", "mid"):
                    pt = _find_child(g, key)
                    if pt and len(pt) >= 3:
                        edge_xs.append(float(pt[1]))
                        edge_ys.append(float(pt[2]))
    if not edge_xs or not edge_ys:
        raise RuntimeError(f"No Edge.Cuts geometry found in {pcb_path}")
    board_bounds = (min(edge_xs), max(edge_xs), min(edge_ys), max(edge_ys))

    footprints: dict[str, FootprintInfo] = {}
    for fp in _find_children(tree, "footprint"):
        lib_id = str(fp[1])
        layer_node = _find_child(fp, "layer")
        fp_layer = str(layer_node[1]) if layer_node and len(layer_node) >= 2 else "F.Cu"
        at = _find_child(fp, "at")
        if not at or len(at) < 3:
            continue
        fx = float(at[1])
        fy = float(at[2])
        frot = float(at[3]) if len(at) > 3 else 0.0

        ref: str | None = None
        for prop in _find_children(fp, "property"):
            if len(prop) >= 3 and prop[1] == "Reference":
                ref = str(prop[2])
                break
        if ref is None:
            for ft in _find_children(fp, "fp_text"):
                if len(ft) >= 3 and ft[1] == "reference":
                    ref = str(ft[2])
                    break
        if not ref:
            continue

        if fp_layer != "F.Cu":
            raise NotImplementedError(
                f"{ref}: CPL export supports F.Cu only; {fp_layer} requires verified "
                "bottom-side coordinate and JLCPCB rotation conventions"
            )
        pads: list[PadInfo] = []
        for p in _find_children(fp, "pad"):
            pnum = str(p[1])
            ptype = str(p[2])
            pat = _find_child(p, "at")
            if not pat or len(pat) < 3:
                continue
            lx = float(pat[1])
            ly = float(pat[2])
            bx, by = local_to_board(fx, fy, frot, lx, ly)
            pads.append(PadInfo(pnum, ptype, lx, ly, bx, by))

        footprints[ref] = FootprintInfo(
            ref=ref,
            lib_id=lib_id,
            layer=fp_layer,
            x=fx,
            y=fy,
            rot=frot,
            pads=tuple(pads),
        )

    return footprints, board_bounds


def load_bom_designators(bom_path: Path) -> list[str]:
    """Return ordered list of unique BOM designators from JLCPCB BOM CSV."""
    designators: list[str] = []
    seen: set[str] = set()
    with bom_path.open(encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            for raw in row["Designator"].split(","):
                d = raw.strip()
                if d and d not in seen:
                    seen.add(d)
                    designators.append(d)
    return designators


def _pad_bbox_center(pads: list[PadInfo]) -> tuple[float, float]:
    soldered = [p for p in pads if p.pad_type != "np_thru_hole"]
    if not soldered:
        raise ValueError("Footprint has no soldered pads")
    xs = [p.board_x for p in soldered]
    ys = [p.board_y for p in soldered]
    return (min(xs) + max(xs)) / 2.0, (min(ys) + max(ys)) / 2.0


def _natural_sort_key(designator: str) -> tuple[Any, ...]:
    parts = re.split(r"(\d+)", designator)
    return tuple(int(p) if p.isdigit() else p for p in parts)


def compute_cpl_rows(
    footprints: dict[str, FootprintInfo],
    bom_designators: list[str],
    board_bounds: tuple[float, float, float, float],
) -> list[CplRow]:
    """Compute true geometric pad-array center CPL rows for every BOM designator."""
    min_x, max_x, min_y, max_y = board_bounds
    rows: list[CplRow] = []

    for des in sorted(bom_designators, key=_natural_sort_key):
        if des in footprints:
            fp = footprints[des]
            bx, by = _pad_bbox_center(list(fp.pads))
        elif re.fullmatch(r"A\d+[LR]", des) and des[:-1] in footprints:
            # Pololu A4988 socket pair split into Left (pins 1-8) and Right (pins 9-16) 1x8 headers
            fp = footprints[des[:-1]]
            side_suffix = des[-1]
            sub_pads = [
                p for p in fp.pads
                if p.number.isdigit() and ((1 <= int(p.number) <= 8) if side_suffix == "L" else (9 <= int(p.number) <= 16))
            ]
            if len(sub_pads) != 8:
                raise RuntimeError(f"Expected 8 pads for split header {des}, found {len(sub_pads)}")
            bx, by = _pad_bbox_center(sub_pads)
        else:
            raise KeyError(f"BOM designator {des!r} not found in PCB footprints")

        if not (min_x <= bx <= max_x and min_y <= by <= max_y):
            raise ValueError(
                f"Computed center for {des} ({bx:.4f}, {by:.4f}) is outside board bounds "
                f"X=[{min_x:.2f}, {max_x:.2f}], Y=[{min_y:.2f}, {max_y:.2f}]"
            )

        if fp.layer != "F.Cu":
            raise NotImplementedError(f"{des}: bottom-side CPL placement is not supported ({fp.layer})")
        cpl_layer = "Top"
        cpl_rot = fp.rot % 360.0
        rows.append(
            CplRow(
                designator=des,
                mid_x=round(bx, 4),
                mid_y=round(-by, 4),
                layer=cpl_layer,
                rotation=round(cpl_rot, 4),
            )
        )

    return rows


def write_cpl_csv(rows: list[CplRow], cpl_path: Path) -> None:
    cpl_path.parent.mkdir(parents=True, exist_ok=True)
    with cpl_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for r in rows:
            writer.writerow([
                r.designator,
                f"{r.mid_x:.4f}mm",
                f"{r.mid_y:.4f}mm",
                r.layer,
                f"{r.rotation:.1f}",
            ])


def read_cpl_csv(cpl_path: Path) -> dict[str, CplRow]:
    result: dict[str, CplRow] = {}
    with cpl_path.open(encoding="utf-8", newline="") as f:
        for row in csv.DictReader(f):
            des = row["Designator"].strip()
            result[des] = CplRow(
                designator=des,
                mid_x=float(row["Mid X"].replace("mm", "").strip()),
                mid_y=float(row["Mid Y"].replace("mm", "").strip()),
                layer=row["Layer"].strip(),
                rotation=float(row["Rotation"].strip()) % 360.0,
            )
    return result


def validate_cpl_file(
    expected_rows: list[CplRow],
    cpl_path: Path,
    tol_mm: float = TOLERANCE_MM,
) -> list[str]:
    """Return list of mismatch error messages (empty list means 100% pass)."""
    actual = read_cpl_csv(cpl_path)
    expected = {r.designator: r for r in expected_rows}
    errors: list[str] = []

    missing = sorted(set(expected) - set(actual), key=_natural_sort_key)
    extra = sorted(set(actual) - set(expected), key=_natural_sort_key)
    if missing:
        errors.append(f"Missing designators in CPL: {', '.join(missing)}")
    if extra:
        errors.append(f"Unexpected designators in CPL: {', '.join(extra)}")

    for des in sorted(set(expected) & set(actual), key=_natural_sort_key):
        exp = expected[des]
        act = actual[des]
        dx = act.mid_x - exp.mid_x
        dy = act.mid_y - exp.mid_y
        if abs(dx) > tol_mm or abs(dy) > tol_mm:
            errors.append(
                f"{des}: pos mismatch actual=({act.mid_x:.4f}, {act.mid_y:.4f}) "
                f"expected=({exp.mid_x:.4f}, {exp.mid_y:.4f}) err=({dx:+.4f}, {dy:+.4f}) mm"
            )
        if act.layer != exp.layer:
            errors.append(f"{des}: layer mismatch actual={act.layer} expected={exp.layer}")
        if abs((act.rotation - exp.rotation + 180.0) % 360.0 - 180.0) > 1e-3:
            errors.append(f"{des}: rotation mismatch actual={act.rotation} expected={exp.rotation}")

    return errors


def render_verification_overlay(
    footprints: dict[str, FootprintInfo],
    rows: list[CplRow],
    board_bounds: tuple[float, float, float, float],
    out_path: Path,
) -> None:
    """Render a high-res top-down verification overlay of PCB pads + CPL centers."""
    from PIL import Image, ImageDraw

    min_x, max_x, min_y, max_y = board_bounds
    margin_mm = 6.0
    scale = 16.0  # px per mm (~2500 x 1600 px)

    w_px = int(round((max_x - min_x + 2 * margin_mm) * scale))
    h_px = int(round((max_y - min_y + 2 * margin_mm) * scale))

    def to_px(bx: float, by: float) -> tuple[float, float]:
        return (bx - min_x + margin_mm) * scale, (by - min_y + margin_mm) * scale

    img = Image.new("RGB", (w_px, h_px), (20, 24, 28))
    draw = ImageDraw.Draw(img)

    # Board outline
    x0, y0 = to_px(min_x, min_y)
    x1, y1 = to_px(max_x, max_y)
    draw.rectangle([x0, y0, x1, y1], fill=(14, 58, 34), outline=(220, 220, 120), width=3)

    # Draw all pads from PCB
    for fp in footprints.values():
        for p in fp.pads:
            px, py = to_px(p.board_x, p.board_y)
            r = 8 if p.pad_type == "thru_hole" else (12 if p.pad_type == "np_thru_hole" else 5)
            color = (210, 175, 75) if p.pad_type == "thru_hole" else (
                (80, 80, 80) if p.pad_type == "np_thru_hole" else (180, 200, 220)
            )
            draw.ellipse([px - r, py - r, px + r, py + r], fill=color, outline=(30, 30, 30), width=1)

    # Draw pad bounding boxes & CPL crosshairs for every CPL row
    for r in rows:
        bx = r.mid_x
        by = -r.mid_y  # back to KiCad board Y
        cx, cy = to_px(bx, by)

        # Find pads for this designator to draw bounding box
        if r.designator in footprints:
            pads = [p for p in footprints[r.designator].pads if p.pad_type != "np_thru_hole"]
        else:
            fp = footprints[r.designator[:-1]]
            side_suffix = r.designator[-1]
            pads = [
                p for p in fp.pads
                if p.number.isdigit() and ((1 <= int(p.number) <= 8) if side_suffix == "L" else (9 <= int(p.number) <= 16))
            ]

        if pads:
            px0, py0 = to_px(min(p.board_x for p in pads) - 0.8, min(p.board_y for p in pads) - 0.8)
            px1, py1 = to_px(max(p.board_x for p in pads) + 0.8, max(p.board_y for p in pads) + 0.8)
            draw.rectangle([px0, py0, px1, py1], outline=(0, 230, 255), width=2)

        # Red/magenta crosshair at CPL Mid X, Mid Y
        arm = 11
        draw.line([cx - arm, cy, cx + arm, cy], fill=(255, 60, 120), width=3)
        draw.line([cx, cy - arm, cx, cy + arm], fill=(255, 60, 120), width=3)
        draw.ellipse([cx - 4, cy - 4, cx + 4, cy + 4], fill=(255, 255, 255), outline=(255, 60, 120), width=2)
        draw.text((cx + 7, cy - 12), r.designator, fill=(255, 255, 255))

    out_path.parent.mkdir(parents=True, exist_ok=True)
    img.save(out_path)


def main() -> int:
    parser = argparse.ArgumentParser(description="Generate or validate JLCPCB CPL from KiCad PCB.")
    parser.add_argument("--pcb", type=Path, default=DEFAULT_PCB)
    parser.add_argument("--bom", type=Path, default=DEFAULT_BOM)
    parser.add_argument("--cpl", type=Path, default=DEFAULT_CPL)
    parser.add_argument("--check", action="store_true", help="Validate existing CPL without modifying it.")
    parser.add_argument("--render-overlay", type=Path, default=None, help="Save pad+CPL verification PNG.")
    args = parser.parse_args()

    footprints, board_bounds = parse_board_geometry(args.pcb)
    bom_designators = load_bom_designators(args.bom)
    expected_rows = compute_cpl_rows(footprints, bom_designators, board_bounds)

    if args.check:
        errors = validate_cpl_file(expected_rows, args.cpl)
        if errors:
            print(f"FAIL: {len(errors)} CPL mismatch(es) in {args.cpl}:")
            for err in errors:
                print(f"  - {err}")
            return 1
        print(f"PASS: {len(expected_rows)}/{len(bom_designators)} placements in {args.cpl} match true pad-array centers (tol={TOLERANCE_MM} mm).")
        return 0

    write_cpl_csv(expected_rows, args.cpl)
    print(f"Wrote {len(expected_rows)} placements to {args.cpl}")

    if args.render_overlay:
        render_verification_overlay(footprints, expected_rows, board_bounds, args.render_overlay)
        print(f"Saved verification overlay to {args.render_overlay}")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
