#!/usr/bin/env python3
"""Rebuild Armothy Carrier PCB fabrication files and clean 3D preview media.

Removes previous preview images/GIFs in .armothy-runtime/pcb-previews/ before
generating the latest version so stale media never accumulates.

Usage:
    .armothy-runtime/venv/bin/python tools/pcb/rebuild_pcb_media.py
    .armothy-runtime/venv/bin/python tools/pcb/rebuild_pcb_media.py --fps 24
    .armothy-runtime/venv/bin/python tools/pcb/rebuild_pcb_media.py --skip-gif
    .armothy-runtime/venv/bin/python tools/pcb/rebuild_pcb_media.py --only-gif --fps 19.2
"""
from __future__ import annotations

import argparse
import concurrent.futures
import json
import shutil
import subprocess
import sys
import zipfile
from pathlib import Path

import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[2]
PCB_DIR = REPO_ROOT / "Hardware" / "Electronics" / "PCB" / "armothy_carrier"
SCH_PATH = PCB_DIR / "armothy_carrier.kicad_sch"
PCB_PATH = PCB_DIR / "armothy_carrier.kicad_pcb"
FAB_DIR = PCB_DIR / "fab"
MEDIA_DIR = REPO_ROOT / ".armothy-runtime" / "pcb-previews"

KICAD_CLI = Path("/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")
FFMPEG_CANDIDATES = [
    Path("/opt/homebrew/opt/ffmpeg-full/bin/ffmpeg"),
    Path("/opt/homebrew/bin/ffmpeg"),
    Path("/usr/local/bin/ffmpeg"),
]


def find_ffmpeg() -> str:
    for p in FFMPEG_CANDIDATES:
        if p.is_file():
            return str(p)
    found = shutil.which("ffmpeg")
    if found:
        return found
    raise FileNotFoundError("ffmpeg not found; install via Homebrew (brew install ffmpeg)")


def clean_previous_media(keep_dir: Path) -> None:
    """Remove all previous preview PNGs, GIFs, JSON reports, and scratch frame dirs."""
    if keep_dir.exists():
        shutil.rmtree(keep_dir)
    keep_dir.mkdir(parents=True, exist_ok=True)


def run_erc_and_drc() -> None:
    erc_json = MEDIA_DIR / "erc_report.json"
    drc_json = MEDIA_DIR / "drc_report.json"
    subprocess.run(
        [str(KICAD_CLI), "sch", "erc", "--severity-all", "--format", "json", "-o", str(erc_json), str(SCH_PATH)],
        check=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    subprocess.run(
        [str(KICAD_CLI), "pcb", "drc", "--severity-all", "--format", "json", "-o", str(drc_json), str(PCB_PATH)],
        check=True,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    erc = json.loads(erc_json.read_text())
    drc = json.loads(drc_json.read_text())
    erc_all = [v for s in erc.get("sheets", []) for v in s.get("violations", [])]
    erc_errs = [v for v in erc_all if v.get("severity") == "error"]
    erc_warns = [v for v in erc_all if v.get("severity") == "warning"]
    drc_all = drc.get("violations", [])
    drc_errs = [v for v in drc_all if v.get("severity") == "error"]
    drc_warns = [v for v in drc_all if v.get("severity") == "warning"]
    drc_unconn = drc.get("unconnected_items", [])
    print(
        f"[ERC/DRC] ERC: {len(erc_errs)} errors, {len(erc_warns)} warnings | "
        f"DRC: {len(drc_errs)} errors, {len(drc_warns)} warnings, {len(drc_unconn)} unconnected"
    )
    if erc_warns:
        counts: dict[str, int] = {}
        for v in erc_warns:
            t = v.get("type", "unknown")
            counts[t] = counts.get(t, 0) + 1
        print("[ERC] Warnings summary:", ", ".join(f"{k}={v}" for k, v in sorted(counts.items())))
    if drc_warns:
        counts = {}
        for v in drc_warns:
            t = v.get("type", "unknown")
            counts[t] = counts.get(t, 0) + 1
        print("[DRC] Warnings summary:", ", ".join(f"{k}={v}" for k, v in sorted(counts.items())))
        for v in drc_warns:
            items = ", ".join(i.get("description", "") for i in v.get("items", []))
            print(f"  - [{v.get('severity')}] {v.get('type')}: {v.get('description')} ({items})")
    if erc_errs or drc_errs or drc_unconn:
        raise RuntimeError(
            f"ERC/DRC failed (erc_errs={len(erc_errs)}, drc_errs={len(drc_errs)}, unconnected={len(drc_unconn)})"
        )


def export_step_and_gerbers() -> None:
    # Refuse stale placement data before deleting/replacing any fabrication outputs.
    # Use the actual board and BOM associated with this export, not generator defaults.
    subprocess.run(
        [sys.executable, "-B", str(REPO_ROOT / "tools/pcb/generate_jlcpcb_cpl.py"),
         "--pcb", str(PCB_PATH),
         "--bom", str(FAB_DIR / "armothy_carrier_jlcpcb_bom.csv"),
         "--cpl", str(FAB_DIR / "armothy_carrier_jlcpcb_cpl.csv"), "--check"],
        check=True,
    )
    FAB_DIR.mkdir(parents=True, exist_ok=True)
    step_out = FAB_DIR / "armothy_carrier.step"
    gerber_dir = FAB_DIR / "gerbers"
    zip_out = FAB_DIR / "armothy_carrier_gerbers.zip"

    # Remove previous gerber artifacts before regenerating
    if gerber_dir.exists():
        shutil.rmtree(gerber_dir)
    gerber_dir.mkdir(parents=True, exist_ok=True)
    if zip_out.exists():
        zip_out.unlink()

    print("[STEP] Exporting full-detail armothy_carrier.step (silkscreen + soldermask + no-dnp)...")
    subprocess.run(
        [
            str(KICAD_CLI), "pcb", "export", "step",
            "--force", "--subst-models", "--no-dnp",
            "--include-silkscreen", "--include-soldermask",
            "-o", str(step_out), str(PCB_PATH),
        ],
        check=True,
        stdout=subprocess.DEVNULL,
    )

    print("[GERBER] Exporting fresh Gerbers + Excellon drills...")
    subprocess.run(
        [
            str(KICAD_CLI), "pcb", "export", "gerbers",
            "--layers", "F.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts",
            "--no-x2", "--subtract-soldermask",
            "-o", str(gerber_dir) + "/", str(PCB_PATH),
        ],
        check=True,
        stdout=subprocess.DEVNULL,
    )
    subprocess.run(
        [
            str(KICAD_CLI), "pcb", "export", "drill",
            "--format", "excellon", "--drill-origin", "absolute",
            "--excellon-units", "mm", "--generate-map", "--map-format", "gerberx2",
            "-o", str(gerber_dir) + "/", str(PCB_PATH),
        ],
        check=True,
        stdout=subprocess.DEVNULL,
    )
    with zipfile.ZipFile(zip_out, "w", zipfile.ZIP_DEFLATED) as zf:
        for p in sorted(gerber_dir.iterdir()):
            if p.is_file():
                zf.write(p, arcname=p.name)
    print(f"[FAB] Wrote {step_out.name} ({step_out.stat().st_size/1e6:.2f} MB) and {zip_out.name} ({zip_out.stat().st_size/1e3:.1f} KB)")


def _make_studio_backdrop(w: int, h: int) -> Image.Image:
    yy, xx = np.mgrid[0:h, 0:w]
    dx = (xx - w * 0.5) / (w * 0.55)
    dy = (yy - h * 0.5) / (h * 0.55)
    r = np.clip(np.sqrt(dx * dx + dy * dy), 0.0, 1.0)
    c_center = np.array([38, 48, 66], dtype=np.float32)
    c_edge = np.array([14, 18, 26], dtype=np.float32)
    bg_arr = (c_center * (1.0 - r[..., None]) + c_edge * r[..., None]).astype(np.uint8)
    return Image.fromarray(bg_arr, mode="RGB").convert("RGBA")


def render_stills() -> None:
    stills = {
        "pcb_top_3d.png": ("top", "-12,0,0", "0.82"),
        "pcb_back_3d.png": ("top", "-12,180,0", "0.82"),
        "pcb_iso_3d.png": ("top", "-22,38,0", "0.78"),
    }
    bg = _make_studio_backdrop(1200, 900)
    tmp_dir = MEDIA_DIR / "_tmp_stills"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    try:
        for fname, (side, rot, zoom) in stills.items():
            raw = tmp_dir / fname
            subprocess.run(
                [
                    str(KICAD_CLI), "pcb", "render",
                    "-o", str(raw),
                    "--width", "1200", "--height", "900",
                    "--side", side,
                    "--background", "transparent",
                    "--quality", "basic",
                    "--perspective",
                    "--zoom", zoom,
                    "--rotate", rot,
                    "--light-top", "0.85",
                    "--light-bottom", "0.95",
                    "--light-side", "0.70",
                    "--light-camera", "0.75",
                    str(PCB_PATH),
                ],
                check=True,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            fg = Image.open(raw).convert("RGBA")
            if fg.size != bg.size:
                fg = fg.resize(bg.size, Image.Resampling.LANCZOS)
            Image.alpha_composite(bg, fg).convert("RGB").save(MEDIA_DIR / fname)
            print(f"[STILL] Saved {MEDIA_DIR / fname}")
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)


def render_spin_gif(fps: float, frames: int, workers: int) -> None:
    ffmpeg = find_ffmpeg()
    raw_dir = MEDIA_DIR / "_tmp_spin_raw"
    comp_dir = MEDIA_DIR / "_tmp_spin_comp"
    palette_png = MEDIA_DIR / "_tmp_palette.png"
    gif_out = MEDIA_DIR / "armothy_carrier_3d_spin.gif"
    raw_dir.mkdir(parents=True, exist_ok=True)
    comp_dir.mkdir(parents=True, exist_ok=True)

    step_deg = 360.0 / frames

    def _render_one(i: int) -> int:
        deg = i * step_deg
        out = raw_dir / f"frame_{i:03d}.png"
        subprocess.run(
            [
                str(KICAD_CLI), "pcb", "render",
                "-o", str(out),
                "--width", "960", "--height", "720",
                "--side", "top",
                "--background", "transparent",
                "--quality", "basic",
                "--perspective",
                "--zoom", "0.75",
                "--rotate", f"-18,{deg:.2f},0",
                "--light-top", "0.85",
                "--light-bottom", "0.95",
                "--light-side", "0.70",
                "--light-camera", "0.75",
                str(PCB_PATH),
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        return i

    try:
        print(f"[GIF] Rendering {frames} supersampled 3D frames ({workers} workers)...")
        with concurrent.futures.ThreadPoolExecutor(max_workers=workers) as ex:
            list(ex.map(_render_one, range(frames)))

        bg = _make_studio_backdrop(720, 540)
        for i in range(frames):
            fg = Image.open(raw_dir / f"frame_{i:03d}.png").convert("RGBA").resize((720, 540), Image.Resampling.LANCZOS)
            Image.alpha_composite(bg, fg).convert("RGB").save(comp_dir / f"frame_{i:03d}.png")

        subprocess.run(
            [
                ffmpeg, "-y", "-framerate", str(fps),
                "-i", str(comp_dir / "frame_%03d.png"),
                "-vf", "palettegen=max_colors=256:stats_mode=diff",
                "-update", "1", str(palette_png),
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        subprocess.run(
            [
                ffmpeg, "-y", "-framerate", str(fps),
                "-i", str(comp_dir / "frame_%03d.png"),
                "-i", str(palette_png),
                "-lavfi", "paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle",
                "-loop", "0", str(gif_out),
            ],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        print(f"[GIF] Saved {gif_out} ({gif_out.stat().st_size/1e6:.2f} MB, {frames} frames @ {fps} fps = {frames/fps:.2f}s loop)")
    finally:
        shutil.rmtree(raw_dir, ignore_errors=True)
        shutil.rmtree(comp_dir, ignore_errors=True)
        if palette_png.exists():
            palette_png.unlink()


def main() -> int:
    ap = argparse.ArgumentParser(description="Clean previous PCB media and rebuild latest fab + 3D renders/GIF.")
    ap.add_argument("--fps", type=float, default=19.2, help="Turntable GIF framerate (default: 19.2 = 3.75s loop)")
    ap.add_argument("--frames", type=int, default=72, help="Frames per 360-deg revolution (default: 72)")
    ap.add_argument("--workers", type=int, default=6, help="Parallel KiCad render workers (default: 6)")
    ap.add_argument("--skip-fab", action="store_true", help="Skip ERC/DRC and STEP/Gerber export")
    ap.add_argument("--skip-stills", action="store_true", help="Skip top/back/iso 3D stills")
    ap.add_argument("--skip-gif", action="store_true", help="Skip 360-deg spinning GIF")
    ap.add_argument("--only-gif", action="store_true", help="Only clean media dir and rebuild the 360-deg GIF")
    args = ap.parse_args()

    if not KICAD_CLI.is_file():
        print(f"ERROR: kicad-cli not found at {KICAD_CLI}", file=sys.stderr)
        return 1

    print(f"[CLEAN] Clearing previous media in {MEDIA_DIR}")
    clean_previous_media(MEDIA_DIR)

    if not args.only_gif and not args.skip_fab:
        run_erc_and_drc()
        export_step_and_gerbers()
    if not args.only_gif and not args.skip_stills:
        render_stills()
    if not args.skip_gif:
        render_spin_gif(fps=args.fps, frames=args.frames, workers=args.workers)

    print("[DONE] Latest PCB media ready in:", MEDIA_DIR)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
