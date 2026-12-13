#!/usr/bin/env python3
"""Rebuild all Armothy 6-DOF documentation media (Fusion renders + cutout + optional PCB GIF/stills).

Removes previous generated media in the target directory (while preserving user source
artwork such as 'Armothy copy.jpg') and outputs the latest renders from live Fusion 360
and KiCad.

By default writes to .armothy-runtime/docs-media-staging/ (respecting the Docs/ freeze).
Pass --apply-to-docs once the Docs/ freeze is lifted to update Docs/media/ directly.

Usage:
    .armothy-runtime/venv/bin/python tools/rebuild_docs_media.py
    .armothy-runtime/venv/bin/python tools/rebuild_docs_media.py --with-pcb
    .armothy-runtime/venv/bin/python tools/rebuild_docs_media.py --apply-to-docs --with-pcb
"""
from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
from collections import deque
from pathlib import Path

import numpy as np
from PIL import Image

REPO_ROOT = Path(__file__).resolve().parents[1]
_VENV_PY = REPO_ROOT / ".armothy-runtime" / "venv" / "bin" / "python"
PYTHON = _VENV_PY if _VENV_PY.exists() else Path(sys.executable)
CALL_PY = REPO_ROOT / "plugins" / "armothy" / "call.py"
PCB_MEDIA_SCRIPT = REPO_ROOT / "tools" / "pcb" / "rebuild_pcb_media.py"
PCB_PREVIEWS = REPO_ROOT / ".armothy-runtime" / "pcb-previews"
STAGING_DIR = REPO_ROOT / ".armothy-runtime" / "docs-media-staging"
DOCS_MEDIA_DIR = REPO_ROOT / "Docs" / "media"
LINEAGE = "urn:adsk.wipprod:dm.lineage:3ghvB-S8TNO4ylNcq4uktw"


def make_hero_cutout(hero_png: Path, cutout_png: Path, tolerance: int = 18) -> None:
    """Create a transparent-background cutout from the Fusion hero render via border flood-fill."""
    img = Image.open(hero_png).convert("RGBA")
    arr = np.array(img, dtype=np.int16)
    h, w, _ = arr.shape
    # Sample background color from the 4 corners
    corners = np.array([arr[0, 0, :3], arr[0, w - 1, :3], arr[h - 1, 0, :3], arr[h - 1, w - 1, :3]])
    bg_rgb = np.median(corners, axis=0)
    dist = np.max(np.abs(arr[:, :, :3] - bg_rgb), axis=2)
    is_bg_candidate = dist <= tolerance

    visited = np.zeros((h, w), dtype=bool)
    q: deque[tuple[int, int]] = deque()
    for x in range(w):
        for y in (0, h - 1):
            if is_bg_candidate[y, x] and not visited[y, x]:
                visited[y, x] = True
                q.append((y, x))
    for y in range(h):
        for x in (0, w - 1):
            if is_bg_candidate[y, x] and not visited[y, x]:
                visited[y, x] = True
                q.append((y, x))

    while q:
        cy, cx = q.popleft()
        for ny, nx in ((cy - 1, cx), (cy + 1, cx), (cy, cx - 1), (cy, cx + 1)):
            if 0 <= ny < h and 0 <= nx < w and not visited[ny, nx] and is_bg_candidate[ny, nx]:
                visited[ny, nx] = True
                q.append((ny, nx))

    out = arr.astype(np.uint8)
    out[visited, 3] = 0
    Image.fromarray(out, mode="RGBA").save(cutout_png)
    print(f"[CUTOUT] Saved {cutout_png}")


def _find_ffmpeg() -> str:
    for p in (Path("/opt/homebrew/opt/ffmpeg-full/bin/ffmpeg"), Path("/opt/homebrew/bin/ffmpeg"), Path("/usr/local/bin/ffmpeg")):
        if p.is_file():
            return str(p)
    found = shutil.which("ffmpeg")
    if found:
        return found
    raise FileNotFoundError("ffmpeg not found")


def _crop_frame_sequence(frame_dir: Path, pad_frac: float = 0.04, max_dim: int = 900, tol: int = 14) -> None:
    """Uniformly crop all frames to the union bounding box of non-background pixels so the robot fills the frame."""
    frames = sorted(frame_dir.glob("frame_*.png"))
    if not frames:
        return
    first = np.array(Image.open(frames[0]).convert("RGB"), dtype=np.int16)
    h, w, _ = first.shape
    corners = np.array([first[0, 0], first[0, w - 1], first[h - 1, 0], first[h - 1, w - 1]])
    bg = np.median(corners, axis=0)

    x0, y0, x1, y1 = w, h, 0, 0
    for fp in frames:
        arr = np.array(Image.open(fp).convert("RGB"), dtype=np.int16)
        mask = np.max(np.abs(arr - bg), axis=2) > tol
        ys, xs = np.nonzero(mask)
        if xs.size:
            x0 = min(x0, int(xs.min()))
            x1 = max(x1, int(xs.max()))
            y0 = min(y0, int(ys.min()))
            y1 = max(y1, int(ys.max()))
    if x1 <= x0 or y1 <= y0:
        return

    bw, bh = x1 - x0 + 1, y1 - y0 + 1
    pad = int(round(max(bw, bh) * pad_frac))
    cx0 = max(0, x0 - pad)
    cy0 = max(0, y0 - pad)
    cx1 = min(w, x1 + 1 + pad)
    cy1 = min(h, y1 + 1 + pad)
    # Keep even dimensions for clean video/gif encoding
    cw = (cx1 - cx0) & ~1
    ch = (cy1 - cy0) & ~1
    cx1 = cx0 + cw
    cy1 = cy0 + ch

    scale = min(1.0, max_dim / max(cw, ch))
    out_w = max(2, int(round(cw * scale)) & ~1)
    out_h = max(2, int(round(ch * scale)) & ~1)

    for fp in frames:
        im = Image.open(fp).convert("RGB").crop((cx0, cy0, cx1, cy1))
        if (out_w, out_h) != (cw, ch):
            im = im.resize((out_w, out_h), Image.Resampling.LANCZOS)
        im.save(fp)
    print(f"[CROP] {frame_dir.name}: ({w}x{h}) -> crop ({cw}x{ch}) -> {out_w}x{out_h}")


def _encode_gif(frame_dir: Path, gif_out: Path, fps: float = 15.0) -> None:
    ffmpeg = _find_ffmpeg()
    pal = frame_dir / "_palette.png"
    if gif_out.exists():
        gif_out.unlink()
    subprocess.run(
        [
            ffmpeg, "-y", "-framerate", str(fps),
            "-i", str(frame_dir / "frame_%03d.png"),
            "-vf", "palettegen=max_colors=256:stats_mode=diff",
            "-update", "1", str(pal),
        ],
        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    subprocess.run(
        [
            ffmpeg, "-y", "-framerate", str(fps),
            "-i", str(frame_dir / "frame_%03d.png"),
            "-i", str(pal),
            "-lavfi", "paletteuse=dither=bayer:bayer_scale=3:diff_mode=rectangle",
            "-loop", "0", str(gif_out),
        ],
        check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    print(f"[GIF] Saved {gif_out} ({gif_out.stat().st_size/1e6:.2f} MB)")


def main() -> int:
    ap = argparse.ArgumentParser(description="Clean previous generated media in staging (or Docs/media/ with --apply-to-docs) and rebuild latest Fusion renders & GIFs.")
    ap.add_argument("--out-dir", type=Path, default=STAGING_DIR, help="Output directory (default: .armothy-runtime/docs-media-staging/)")
    ap.add_argument("--apply-to-docs", action="store_true", help="Write directly to Docs/media/ (only use once Docs/ freeze is lifted)")
    ap.add_argument("--with-pcb", action="store_true", help="Also rebuild and include latest Carrier PCB 3D stills + spinning GIF")
    ap.add_argument("--with-gifs", action="store_true", help="Also capture 6-DOF wave & gripper motion GIFs from Fusion")
    ap.add_argument("--gif-frames", type=int, default=36, help="Frames per motion GIF loop (default: 36)")
    ap.add_argument("--gif-fps", type=float, default=15.0, help="Motion GIF framerate (default: 15.0)")
    ap.add_argument("--fps", type=float, default=19.2, help="PCB spinning GIF framerate when --with-pcb is set (default: 19.2)")
    args = ap.parse_args()

    out_dir = (DOCS_MEDIA_DIR if args.apply_to_docs else args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    print(f"[FUSION] Rendering fresh 6-DOF views into {out_dir}...")
    payload = {
        "lineage": LINEAGE,
        "step": "render_docs_media",
        "params": {"out_dir": str(out_dir)},
    }
    subprocess.run(
        [str(PYTHON), str(CALL_PY), "fusion_phase2_step", json.dumps(payload)],
        cwd=str(REPO_ROOT),
        check=True,
    )

    hero_png = out_dir / "armothy-6dof-hero.png"
    cutout_png = out_dir / "armothy-6dof-hero-cutout.png"
    if hero_png.is_file():
        make_hero_cutout(hero_png, cutout_png)

    banner_png = out_dir / "armothy-6dof-banner.png"
    banner_cutout_png = out_dir / "armothy-6dof-banner-cutout.png"
    if banner_png.is_file():
        make_hero_cutout(banner_png, banner_cutout_png)

    if args.with_gifs:
        tmp_frames = out_dir / "_tmp_motion_frames"
        if tmp_frames.exists():
            shutil.rmtree(tmp_frames)
        try:
            print(f"[FUSION] Capturing {args.gif_frames}-frame 6-DOF wave + gripper cycle motions...")
            mpayload = {
                "lineage": LINEAGE,
                "step": "render_motion_frames",
                "params": {"out_dir": str(tmp_frames), "frames": args.gif_frames},
            }
            subprocess.run(
                [str(PYTHON), str(CALL_PY), "fusion_phase2_step", json.dumps(mpayload)],
                cwd=str(REPO_ROOT),
                check=True,
            )
            _crop_frame_sequence(tmp_frames / "wave", pad_frac=0.04, max_dim=900)
            _crop_frame_sequence(tmp_frames / "gripper", pad_frac=0.04, max_dim=800)
            _encode_gif(tmp_frames / "wave", out_dir / "armothy-6dof-wave.gif", fps=args.gif_fps)
            _encode_gif(tmp_frames / "gripper", out_dir / "armothy-gripper-cycle.gif", fps=args.gif_fps)
        finally:
            shutil.rmtree(tmp_frames, ignore_errors=True)

    if args.with_pcb:
        print("[PCB] Rebuilding fresh Carrier PCB stills + 360-deg GIF...")
        subprocess.run(
            [str(PYTHON), str(PCB_MEDIA_SCRIPT), "--skip-fab", "--fps", str(args.fps)],
            cwd=str(REPO_ROOT),
            check=True,
        )
        pcb_map = {
            "armothy_carrier_3d_spin.gif": "armothy-carrier-pcb-spin.gif",
            "pcb_top_3d.png": "armothy-carrier-pcb-top.png",
            "pcb_back_3d.png": "armothy-carrier-pcb-back.png",
        }
        for src_name, dst_name in pcb_map.items():
            dst = out_dir / dst_name
            if dst.exists():
                dst.unlink()
            shutil.copy2(PCB_PREVIEWS / src_name, dst)
            print(f"[PCB] Copied {dst}")

    print(f"[DONE] Latest documentation media ready in: {out_dir}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
