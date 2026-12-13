#!/usr/bin/env python3
"""Safe maintenance and cleanup utility for .armothy-runtime/.

Never removes active venv/, bin/konnect, pcb-previews/, installation.json, or
the active fusion-mcp/jobs.sqlite3 database itself (only prunes/vacuums old rows).

Usage:
    .armothy-runtime/venv/bin/python tools/clean_runtime.py --dry-run
    .armothy-runtime/venv/bin/python tools/clean_runtime.py
    .armothy-runtime/venv/bin/python tools/clean_runtime.py --keep-terminal 100 --max-age-days 14
"""
from __future__ import annotations

import argparse
import shutil
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
RUNTIME = REPO_ROOT / ".armothy-runtime"
sys.path.insert(0, str(REPO_ROOT / "plugins" / "armothy"))


def _dir_size(path: Path) -> int:
    if not path.exists():
        return 0
    if path.is_file() or path.is_symlink():
        try:
            return path.stat().st_size
        except OSError:
            return 0
    total = 0
    for p in path.rglob("*"):
        if p.is_file() and not p.is_symlink():
            try:
                total += p.stat().st_size
            except OSError:
                pass
    return total


def _fmt_bytes(num: int) -> str:
    for unit in ("B", "KB", "MB", "GB"):
        if num < 1024 or unit == "GB":
            return f"{num:.2f} {unit}" if unit != "B" else f"{num} B"
        num /= 1024.0
    return f"{num:.2f} GB"


def report_usage(header: str) -> None:
    print(f"\n=== {header} ===")
    if not RUNTIME.exists():
        print("  (.armothy-runtime does not exist)")
        return
    rows = []
    total = 0
    for child in sorted(RUNTIME.iterdir()):
        sz = _dir_size(child)
        total += sz
        rows.append((sz, child.name + ("/" if child.is_dir() else "")))
    rows.sort(reverse=True)
    for sz, name in rows:
        print(f"  { _fmt_bytes(sz):>10}  {name}")
    print(f"  {'-' * 10}  {'-' * 24}")
    print(f"  { _fmt_bytes(total):>10}  TOTAL")


def _remove_path(path: Path, dry_run: bool, label: str) -> int:
    if not path.exists() and not path.is_symlink():
        return 0
    sz = _dir_size(path)
    action = "[DRY-RUN] Would remove" if dry_run else "[CLEAN] Removed"
    print(f"{action} {label} ({_fmt_bytes(sz)})")
    if not dry_run:
        if path.is_dir() and not path.is_symlink():
            shutil.rmtree(path, ignore_errors=True)
        else:
            path.unlink(missing_ok=True)
    return sz


def main() -> int:
    ap = argparse.ArgumentParser(description="Clean expired caches, leaked temp files, and bloated job rows in .armothy-runtime/.")
    ap.add_argument("--dry-run", action="store_true", help="Report what would be cleaned without deleting anything")
    ap.add_argument("--tmp-max-age-hours", type=float, default=24.0, help="Remove tmp/ entries older than N hours (default: 24, 0 = all)")
    ap.add_argument("--keep-terminal", type=int, default=100, help="Keep last N terminal rows in jobs.sqlite3 (default: 100)")
    ap.add_argument("--max-age-days", type=float, default=14.0, help="Prune terminal rows older than N days (default: 14)")
    ap.add_argument("--keep-responses", type=int, default=25, help="Retain at most N response groups in fusion-mcp/responses/ (default: 25, 0 = clear all)")
    ap.add_argument("--clean-staging", action="store_true", help="Also clear docs-media-staging/")
    args = ap.parse_args()

    if not RUNTIME.exists():
        print("No .armothy-runtime directory found.")
        return 0

    report_usage("Disk Usage Before Cleanup")
    reclaimed = 0

    # 1. Purge pip-cache/
    reclaimed += _remove_path(RUNTIME / "pip-cache", args.dry_run, ".armothy-runtime/pip-cache/")

    # 2. Remove orphaned cache/ezdxf/
    reclaimed += _remove_path(RUNTIME / "cache" / "ezdxf", args.dry_run, ".armothy-runtime/cache/ezdxf/")

    # 3. Clean expired tmp/ entries
    tmp_dir = RUNTIME / "tmp"
    if tmp_dir.is_dir():
        cutoff = time.time() - args.tmp_max_age_hours * 3600.0
        for child in sorted(tmp_dir.iterdir()):
            try:
                mtime = child.stat().st_mtime
            except OSError:
                continue
            if args.tmp_max_age_hours <= 0 or mtime < cutoff:
                reclaimed += _remove_path(child, args.dry_run, f".armothy-runtime/tmp/{child.name}")

    # 4. Clean fusion-mcp/event-*.json orphans
    fmcp = RUNTIME / "fusion-mcp"
    if fmcp.is_dir():
        event_files = list(fmcp.glob("event-*.json"))
        if event_files:
            ev_bytes = sum(_dir_size(p) for p in event_files)
            action = "[DRY-RUN] Would remove" if args.dry_run else "[CLEAN] Removed"
            print(f"{action} {len(event_files)} orphaned fusion-mcp/event-*.json files ({_fmt_bytes(ev_bytes)})")
            if not args.dry_run:
                for p in event_files:
                    p.unlink(missing_ok=True)
            reclaimed += ev_bytes

        # 5. Prune fusion-mcp/responses/
        resp_dir = fmcp / "responses"
        if resp_dir.is_dir():
            all_resp = sorted(resp_dir.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True)
            keep_stems: set[str] = set()
            if args.keep_responses > 0:
                for p in all_resp:
                    stem = p.name.split(".")[0]
                    if len(keep_stems) < args.keep_responses:
                        keep_stems.add(stem)
            to_delete = [p for p in all_resp if p.name.split(".")[0] not in keep_stems]
            if to_delete:
                del_bytes = sum(_dir_size(p) for p in to_delete)
                action = "[DRY-RUN] Would remove" if args.dry_run else "[CLEAN] Removed"
                print(f"{action} {len(to_delete)} files in fusion-mcp/responses/ ({_fmt_bytes(del_bytes)})")
                if not args.dry_run:
                    for p in to_delete:
                        p.unlink(missing_ok=True)
                reclaimed += del_bytes

        # 6. Prune & VACUUM jobs.sqlite3
        db_path = fmcp / "jobs.sqlite3"
        if db_path.is_file():
            before_db = _dir_size(db_path) + _dir_size(fmcp / "jobs.sqlite3-wal")
            if args.dry_run:
                print(f"[DRY-RUN] Would prune & VACUUM fusion-mcp/jobs.sqlite3 (currently {_fmt_bytes(before_db)})")
            else:
                from jobs import Jobs

                ledger = Jobs(db_path)
                res = ledger.prune(
                    keep_terminal=args.keep_terminal,
                    max_age_days=args.max_age_days,
                    vacuum=True,
                    spill_existing=True,
                )
                after_db = _dir_size(db_path) + _dir_size(fmcp / "jobs.sqlite3-wal")
                saved = max(0, before_db - after_db)
                reclaimed += saved
                print(
                    f"[CLEAN] Pruned jobs.sqlite3: removed={res['removed']}, spilled={res['spilled']}, "
                    f"{_fmt_bytes(before_db)} -> {_fmt_bytes(after_db)} (saved {_fmt_bytes(saved)})"
                )

    # 7. Optional docs-media-staging/
    if args.clean_staging:
        staging = RUNTIME / "docs-media-staging"
        if staging.is_dir():
            for child in sorted(staging.iterdir()):
                reclaimed += _remove_path(child, args.dry_run, f".armothy-runtime/docs-media-staging/{child.name}")

    print(f"\nEstimated space reclaimed: {_fmt_bytes(reclaimed)}")
    if not args.dry_run:
        report_usage("Disk Usage After Cleanup")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
